// C++ port of path_trajectory.py (see trajectory.hpp). Kept line-for-line close to the Python
// so the two can be diffed; numpy semantics are reproduced where they matter (np.gradient
// edges, np.interp clipping, np.convolve 'full' + truncation, np.arange lengths).
#include "robochief_nav2_plugins/trajectory.hpp"

#include <algorithm>
#include <limits>
#include <numeric>

namespace robochief_nav2_plugins
{
namespace
{
using Vec = std::vector<double>;
constexpr double PI = M_PI;

double wrap_pi(double a) {return std::fmod(std::fmod(a + PI, 2 * PI) + 2 * PI, 2 * PI) - PI;}   // (a+pi) % 2pi - pi

// np.interp: xp increasing, clipped at the ends.
double interp(double x, const Vec & xp, const Vec & fp)
{
  if (x <= xp.front()) {return fp.front();}
  if (x >= xp.back()) {return fp.back();}
  const auto it = std::upper_bound(xp.begin(), xp.end(), x);
  const size_t j = static_cast<size_t>(it - xp.begin());
  const double x0 = xp[j - 1], x1 = xp[j];
  if (x1 - x0 <= 0.0) {return fp[j];}
  return fp[j - 1] + (fp[j] - fp[j - 1]) * (x - x0) / (x1 - x0);
}

// np.gradient on uniform spacing h, edge_order=1.
Vec gradient(const Vec & f, double h)
{
  const size_t n = f.size();
  Vec g(n, 0.0);
  if (n < 2) {return g;}
  g[0] = (f[1] - f[0]) / h;
  g[n - 1] = (f[n - 1] - f[n - 2]) / h;
  for (size_t i = 1; i + 1 < n; ++i) {g[i] = (f[i + 1] - f[i - 1]) / (2 * h);}
  return g;
}

Vec unwrap(const Vec & a)
{
  Vec o(a);
  for (size_t i = 1; i < o.size(); ++i) {
    const double d = a[i] - a[i - 1];
    o[i] = o[i - 1] + wrap_pi(d) + ((wrap_pi(d) == -PI && d > 0) ? 2 * PI : 0.0);
  }
  return o;
}

// scipy CubicSpline(x, y, bc_type='clamped') evaluated at xs (first derivative 0 at both ends).
Vec clamped_spline(const Vec & x, const Vec & y, const Vec & xs)
{
  const size_t n = x.size();
  // Solve for the second derivatives M with clamped ends (tridiagonal, Thomas algorithm).
  Vec a(n), b(n), c(n), d(n), M(n);
  for (size_t i = 0; i < n; ++i) {
    if (i == 0) {
      const double h = x[1] - x[0];
      a[i] = 0; b[i] = 2 * h; c[i] = h; d[i] = 6 * ((y[1] - y[0]) / h - 0.0);
    } else if (i == n - 1) {
      const double h = x[n - 1] - x[n - 2];
      a[i] = h; b[i] = 2 * h; c[i] = 0; d[i] = 6 * (0.0 - (y[n - 1] - y[n - 2]) / h);
    } else {
      const double h0 = x[i] - x[i - 1], h1 = x[i + 1] - x[i];
      a[i] = h0; b[i] = 2 * (h0 + h1); c[i] = h1;
      d[i] = 6 * ((y[i + 1] - y[i]) / h1 - (y[i] - y[i - 1]) / h0);
    }
  }
  for (size_t i = 1; i < n; ++i) {
    const double m = a[i] / b[i - 1];
    b[i] -= m * c[i - 1];
    d[i] -= m * d[i - 1];
  }
  M[n - 1] = d[n - 1] / b[n - 1];
  for (size_t i = n - 1; i-- > 0;) {M[i] = (d[i] - c[i] * M[i + 1]) / b[i];}
  Vec out(xs.size());
  for (size_t k = 0; k < xs.size(); ++k) {
    const double xv = std::clamp(xs[k], x.front(), x.back());
    size_t i = static_cast<size_t>(std::upper_bound(x.begin(), x.end(), xv) - x.begin());
    i = std::clamp<size_t>(i, 1, n - 1) - 1;
    const double h = x[i + 1] - x[i], t0 = x[i + 1] - xv, t1 = xv - x[i];
    out[k] = M[i] * t0 * t0 * t0 / (6 * h) + M[i + 1] * t1 * t1 * t1 / (6 * h) +
      (y[i] / h - M[i] * h / 6) * t0 + (y[i + 1] / h - M[i + 1] * h / 6) * t1;
  }
  return out;
}

// scipy.ndimage.minimum_filter1d(v, size, mode='nearest')
Vec min_filter(const Vec & v, int size)
{
  const int n = static_cast<int>(v.size()), r = size / 2;
  Vec o(n);
  for (int i = 0; i < n; ++i) {
    double m = std::numeric_limits<double>::infinity();
    for (int j = i - r; j <= i + r; ++j) {m = std::min(m, v[std::clamp(j, 0, n - 1)]);}
    o[i] = m;
  }
  return o;
}

// Centripetal Catmull-Rom through W. Returns points and the index of each waypoint.
void catmull_rom(const std::vector<std::array<double, 2>> & W, std::vector<std::array<double, 2>> & out,
  std::vector<size_t> & idx, double step = 0.002)
{
  std::vector<std::array<double, 2>> P;
  P.push_back({2 * W[0][0] - W[1][0], 2 * W[0][1] - W[1][1]});
  P.insert(P.end(), W.begin(), W.end());
  const auto & a = W[W.size() - 1], & b = W[W.size() - 2];
  P.push_back({2 * a[0] - b[0], 2 * a[1] - b[1]});
  out.assign(1, W[0]);
  idx.assign(1, 0);
  auto nrm = [](const std::array<double, 2> & p, const std::array<double, 2> & q) {
      return std::hypot(p[0] - q[0], p[1] - q[1]);
    };
  for (size_t i = 1; i + 2 < P.size(); ++i) {
    const auto & p0 = P[i - 1], & p1 = P[i], & p2 = P[i + 1], & p3 = P[i + 2];
    const double t1 = std::sqrt(nrm(p1, p0)), t2 = t1 + std::sqrt(nrm(p2, p1)), t3 = t2 + std::sqrt(nrm(p3, p2));
    const int n = std::max(static_cast<int>(nrm(p2, p1) / step), 20);
    for (int k = 1; k < n; ++k) {
      const double t = t1 + (t2 - t1) * k / (n - 1);
      std::array<double, 2> r;
      for (int c = 0; c < 2; ++c) {
        const double a1 = (t1 - t) / t1 * p0[c] + t / t1 * p1[c];
        const double a2 = (t2 - t) / (t2 - t1) * p1[c] + (t - t1) / (t2 - t1) * p2[c];
        const double a3 = (t3 - t) / (t3 - t2) * p2[c] + (t - t2) / (t3 - t2) * p3[c];
        const double b1 = (t2 - t) / t2 * a1 + t / t2 * a2;
        const double b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3;
        r[c] = (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2;
      }
      out.push_back(r);
    }
    idx.push_back(idx.back() + n - 1);
  }
}

// Forward (a_max) / backward (a_dec) passes: starts at v0, ends at 0, tangential accel inside the grip circle.
Vec profile(double ds, const Vec & vcap, double a_max, const Vec & kappa, double a_dec, double v0)
{
  Vec v(vcap);
  v[0] = std::min(v0, vcap[0]);
  v.back() = 0.0;
  const int n = static_cast<int>(v.size());
  for (int i = 1; i < n; ++i) {
    const double at2 = std::max(a_max * a_max - std::pow(v[i - 1] * v[i - 1] * kappa[i - 1], 2), 0.0);
    v[i] = std::min(v[i], std::sqrt(v[i - 1] * v[i - 1] + 2.0 * std::sqrt(at2) * ds));
  }
  const double ad = a_dec > 0 ? a_dec : a_max;
  for (int i = n - 2; i >= 0; --i) {
    const double at2 = std::max(ad * ad - std::pow(v[i + 1] * v[i + 1] * kappa[i + 1], 2), 0.0);
    v[i] = std::min(v[i], std::sqrt(v[i + 1] * v[i + 1] + 2.0 * std::sqrt(at2) * ds));
  }
  return v;
}

Trajectory timed(const Vec & s, const std::vector<std::array<double, 2>> & P, const Vec & psi, const Vec & tang,
  const Vec & dpsi, const Vec & knot_s, const Vec & v, double lin, double smooth, double v0)
{
  const size_t n = s.size();
  Vec t_s(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    t_s[i] = t_s[i - 1] + 2.0 * (s[i] - s[i - 1]) / std::max(v[i] + v[i - 1], EPS);
  }
  const size_t nt = static_cast<size_t>(std::ceil((t_s.back() + DT) / DT));
  Vec vt(nt);
  for (size_t i = 0; i < nt; ++i) {vt[i] = interp(i * DT, t_s, v);}
  const int k = std::max(static_cast<int>(std::lround(smooth / DT)), 1);
  // np.convolve(r_[vt, zeros(k)], ones(k)/k)[:len(vt)+k]: trailing mean over k samples;
  // before the start the speed is v0 (the Python pads with zeros, v0 = 0).
  Vec x(vt);
  x.insert(x.end(), k, 0.0);
  Vec f(x.size());
  for (size_t j = 0; j < x.size(); ++j) {
    double acc = 0.0;
    for (int m = 0; m < k; ++m) {
      const long q = static_cast<long>(j) - m;
      acc += q >= 0 ? x[q] : v0;
    }
    f[j] = acc / k;
  }
  f.back() = 0.0;
  const size_t N = f.size();
  Vec ts(N), st(N, 0.0);
  for (size_t i = 0; i < N; ++i) {ts[i] = i * DT;}
  for (size_t i = 1; i < N; ++i) {st[i] = st[i - 1] + (f[i] + f[i - 1]) / 2 * DT;}
  const double scale = s.back() / st.back();
  for (auto & q : st) {q *= scale;}

  Vec Px(n), Py(n);
  for (size_t i = 0; i < n; ++i) {Px[i] = P[i][0]; Py[i] = P[i][1];}
  Trajectory tr;
  tr.ts = ts;
  tr.P.resize(N); tr.V.resize(N); tr.A.resize(N);
  Vec vx(N), vy(N), vw(N);
  for (size_t i = 0; i < N; ++i) {
    const double tg = interp(st[i], s, tang);
    tr.P[i] = {interp(st[i], s, Px), interp(st[i], s, Py), interp(st[i], s, psi)};
    vx[i] = lin * f[i] * std::cos(tg);
    vy[i] = lin * f[i] * std::sin(tg);
    vw[i] = interp(st[i], s, dpsi) * f[i];
    tr.V[i] = {vx[i], vy[i], vw[i]};
  }
  const Vec ax = gradient(vx, DT), ay = gradient(vy, DT), aw = gradient(vw, DT);
  for (size_t i = 0; i < N; ++i) {tr.A[i] = {ax[i], ay[i], aw[i]};}
  tr.A.front() = {0, 0, 0};
  tr.A.back() = {0, 0, 0};
  for (double ks : knot_s) {tr.knots.push_back(interp(ks, st, ts));}
  return tr;
}
}  // namespace

std::array<double, 3> wheel_speeds(double vx_w, double vy_w, double wz, double yaw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double vbx = c * vx_w + s * vy_w, vby = -s * vx_w + c * vy_w;
  std::array<double, 3> w;
  const double ang[3] = {0.0, 2 * PI / 3, 4 * PI / 3};
  for (int i = 0; i < 3; ++i) {
    w[i] = (-std::sin(ang[i]) * vbx + std::cos(ang[i]) * vby + BASE_RADIUS * wz) / WHEEL_RADIUS;
  }
  return w;
}

void Trajectory::sample(double t, Vec3 & p, Vec3 & v, Vec3 & a) const
{
  t = std::clamp(t, 0.0, duration());
  const double fi = t / DT;
  size_t i = std::min(static_cast<size_t>(fi), ts.size() - 1);
  const size_t j = std::min(i + 1, ts.size() - 1);
  const double w = std::clamp(fi - i, 0.0, 1.0);
  for (int k = 0; k < 3; ++k) {
    p[k] = P[i][k] + (P[j][k] - P[i][k]) * w;
    v[k] = V[i][k] + (V[j][k] - V[i][k]) * w;
    a[k] = A[i][k] + (A[j][k] - A[i][k]) * w;
  }
}

Peaks Trajectory::peaks() const
{
  Peaks p{0, 0, 0, 0, 0};
  for (size_t i = 0; i < ts.size(); ++i) {
    p.v = std::max(p.v, std::hypot(V[i][0], V[i][1]));
    p.a = std::max(p.a, std::hypot(A[i][0], A[i][1]));
    p.w = std::max(p.w, std::abs(V[i][2]));
    p.alpha = std::max(p.alpha, std::abs(A[i][2]));
    for (double ws : wheel_speeds(V[i][0], V[i][1], V[i][2], P[i][2])) {p.wheel = std::max(p.wheel, std::abs(ws));}
  }
  return p;
}

Trajectory plan(const std::vector<Vec3> & waypoints, const Limits & lim, double v0)
{
  std::vector<Vec3> W(waypoints);
  if (W.size() < 2) {throw PlanError("need at least 2 waypoints");}
  auto d2 = [](const Vec3 & p, const Vec3 & q) {return std::hypot(p[0] - q[0], p[1] - q[1]);};
  std::vector<size_t> kept{0};
  for (size_t i = 1; i < W.size(); ++i) {
    if (d2(W[i], W[kept.back()]) >= MIN_SPACING) {
      kept.push_back(i);
    } else if (i == W.size() - 1 && kept.size() > 1) {
      kept.back() = i;
    }
  }
  if (kept.back() != W.size() - 1) {kept.push_back(W.size() - 1);}
  std::vector<bool> keep(W.size(), false);
  for (auto i : kept) {keep[i] = true;}
  keep.back() = (keep.back() && d2(W.back(), W.front()) > 1e-3) || kept.size() > 2;
  const size_t nkeep = std::count(keep.begin(), keep.end(), true);
  const bool rotate_only = nkeep < 2;

  Vec s, tang, kappa, psi, knot_s;
  std::vector<std::array<double, 2>> P;
  if (rotate_only) {
    const double y0 = W[0][2];
    double y1 = std::isnan(W.back()[2]) ? y0 : W.back()[2];
    y1 = y0 + wrap_pi(y1 - y0);
    if (std::abs(y1 - y0) < 1e-3) {throw PlanError("already at the goal");}
    const double L = std::abs(y1 - y0) * BASE_RADIUS;
    const int ns = std::max(static_cast<int>(L / DS * 4), 3);
    for (int i = 0; i < ns; ++i) {s.push_back(L * i / (ns - 1));}
    P.assign(ns, {W[0][0], W[0][1]});
    tang.assign(ns, 0.0);
    kappa.assign(ns, 0.0);
    for (double q : s) {psi.push_back(y0 + (y1 - y0) * q / s.back());}
    knot_s = {0.0, s.back()};
  } else {
    std::vector<Vec3> K;
    for (size_t i = 0; i < W.size(); ++i) {if (keep[i]) {K.push_back(W[i]);}}
    std::vector<std::array<double, 2>> W2, raw;
    for (auto & k : K) {W2.push_back({k[0], k[1]});}
    std::vector<size_t> idx;
    catmull_rom(W2, raw, idx);
    Vec d(raw.size(), 0.0);
    for (size_t i = 1; i < raw.size(); ++i) {d[i] = d[i - 1] + std::hypot(raw[i][0] - raw[i - 1][0], raw[i][1] - raw[i - 1][1]);}
    const int ns = std::max(static_cast<int>(std::ceil(d.back() / DS)), 2) + 1;
    Vec rx(raw.size()), ry(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {rx[i] = raw[i][0]; ry[i] = raw[i][1];}
    for (int i = 0; i < ns; ++i) {
      const double q = d.back() * i / (ns - 1);
      s.push_back(q);
      P.push_back({interp(q, d, rx), interp(q, d, ry)});
    }
    for (auto i : idx) {knot_s.push_back(d[i]);}
    const double h = s[1] - s[0];
    Vec px(ns), py(ns);
    for (int i = 0; i < ns; ++i) {px[i] = P[i][0]; py[i] = P[i][1];}
    const Vec gx = gradient(px, h), gy = gradient(py, h);
    Vec ang(ns);
    for (int i = 0; i < ns; ++i) {ang[i] = std::atan2(gy[i], gx[i]);}
    tang = unwrap(ang);
    kappa = gradient(tang, h);
    for (auto & k : kappa) {k = std::abs(k);}
    Vec yaw;
    for (size_t i = 0; i < K.size(); ++i) {
      yaw.push_back(std::isnan(K[i][2]) ? interp(knot_s[i], s, tang) : K[i][2]);
    }
    Vec yu{yaw[0]};
    for (size_t i = 1; i < yaw.size(); ++i) {yu.push_back(yu.back() + wrap_pi(yaw[i] - yaw[i - 1]));}
    psi = clamped_spline(knot_s, yu, s);
  }

  const double lin = rotate_only ? 0.0 : 1.0;
  const size_t ns = s.size();
  const double ds = (s.back() - s.front()) / (ns - 1);
  const Vec dpsi = gradient(psi, ds), ddpsi = gradient(dpsi, ds);
  Vec vcap(ns);
  for (size_t i = 0; i < ns; ++i) {
    const auto w = wheel_speeds(lin * std::cos(tang[i]), lin * std::sin(tang[i]), dpsi[i], psi[i]);
    const double unit = std::max({std::abs(w[0]), std::abs(w[1]), std::abs(w[2])});
    vcap[i] = std::min({rotate_only ? std::numeric_limits<double>::infinity() : lim.v_max,
        std::sqrt(lim.a_max / std::max(kappa[i], EPS)),
        lim.w_max / std::max(std::abs(dpsi[i]), EPS),
        std::sqrt(lim.alpha_max / std::max(std::abs(ddpsi[i]), EPS)),
        lim.wheel_max / std::max(unit, EPS)});
  }
  const double vmax = *std::max_element(vcap.begin(), vcap.end());
  vcap = min_filter(vcap, 2 * static_cast<int>(std::ceil(vmax * lim.smooth / ds)) + 1);
  double a_rate = rotate_only ? lim.alpha_max * BASE_RADIUS * 0.5 : lim.a_max;
  double d_rate = (lim.a_dec > 0 && !rotate_only) ? lim.a_dec : a_rate;
  const double a_lim = rotate_only ? lim.a_max : std::max(lim.a_max, d_rate);
  const double v_start = rotate_only ? 0.0 : v0;
  Trajectory tr;
  for (int it = 0; it < 6; ++it) {
    Vec v = profile(ds, vcap, a_rate, kappa, d_rate, v_start);
    if (v[0] < v_start - 0.01) {
      // Too fast to slow down in time at d_rate: brake harder, up to 1.5 x (as the controller's own
      // hold-back). Lowering the rates instead, as below, made it start ever slower: a 100 s plan.
      const double d_max = 1.5 * a_lim;
      while (v[0] < v_start - 0.01 && d_rate < d_max) {
        d_rate = std::min(d_rate * 1.05, d_max);
        v = profile(ds, vcap, a_rate, kappa, d_rate, v_start);
      }
      tr = timed(s, P, psi, tang, dpsi, knot_s, v, lin, lim.smooth, v[0]);
      break;
    }
    tr = timed(s, P, psi, tang, dpsi, knot_s, v, lin, lim.smooth, v_start);
    const double a_peak = rotate_only ? 0.0 : tr.peaks().a;
    if (a_peak <= a_lim * 1.02) {break;}
    a_rate *= a_lim / a_peak;
    d_rate *= a_lim / a_peak;
  }
  return tr;
}

std::vector<std::array<double, 2>> simplify(const std::vector<std::array<double, 2>> & pts, double tol)
{
  if (pts.size() < 3) {return pts;}
  std::vector<bool> keep(pts.size(), false);
  keep.front() = keep.back() = true;
  std::vector<std::pair<size_t, size_t>> stack{{0, pts.size() - 1}};
  while (!stack.empty()) {
    auto [i, j] = stack.back();
    stack.pop_back();
    const double ax = pts[i][0], ay = pts[i][1], bx = pts[j][0], by = pts[j][1];
    const double L = std::hypot(bx - ax, by - ay);
    double dmax = -1;
    size_t imax = i;
    for (size_t k = i + 1; k < j; ++k) {
      // to the segment, not the infinite line: a path that doubles back on itself keeps its turning point
      const double u = L < EPS ? 0.0 :
        std::clamp(((pts[k][0] - ax) * (bx - ax) + (pts[k][1] - ay) * (by - ay)) / (L * L), 0.0, 1.0);
      const double d = std::hypot(pts[k][0] - ax - u * (bx - ax), pts[k][1] - ay - u * (by - ay));
      if (d > dmax) {dmax = d; imax = k;}
    }
    if (dmax > tol) {
      keep[imax] = true;
      stack.push_back({i, imax});
      stack.push_back({imax, j});
    }
  }
  std::vector<std::array<double, 2>> out;
  for (size_t k = 0; k < pts.size(); ++k) {if (keep[k]) {out.push_back(pts[k]);}}
  return out;
}

}  // namespace robochief_nav2_plugins
