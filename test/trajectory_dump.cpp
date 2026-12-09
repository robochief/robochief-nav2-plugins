// stdin: "v_max a_max w_max alpha_max wheel_max smooth a_dec v0" then lines "x y yaw" (yaw "nan" = along the path)
// stdout: "duration peak_v peak_a peak_w peak_wheel", then every 0.02 s "t x y yaw vx vy wz"
#include <cstdio>
#include <iostream>
#include <string>
#include "robochief_nav2_plugins/trajectory.hpp"
using namespace robochief_nav2_plugins;
int main()
{
  Limits l; double v0;
  std::cin >> l.v_max >> l.a_max >> l.w_max >> l.alpha_max >> l.wheel_max >> l.smooth >> l.a_dec >> v0;
  std::vector<Vec3> w; std::string a, b, c;
  while (std::cin >> a >> b >> c) {w.push_back({std::stod(a), std::stod(b), c == "nan" ? NAN : std::stod(c)});}
  try {
    auto tr = plan(w, l, v0);
    auto p = tr.peaks();
    std::printf("%.6f %.6f %.6f %.6f %.6f\n", tr.duration(), p.v, p.a, p.w, p.wheel);
    Vec3 P, V, A;
    for (double t = 0; t <= tr.duration() + 1e-9; t += 0.02) {
      tr.sample(t, P, V, A);
      std::printf("%.4f %.6f %.6f %.6f %.6f %.6f %.6f\n", t, P[0], P[1], P[2], V[0], V[1], V[2]);
    }
  } catch (const std::exception & e) {std::printf("ERROR %s\n", e.what()); return 2;}
}
