// Offline stdin: source_ns, gravity in body axes, angular velocity in body axes.
#include "jljwholebody_deploy/stick_imu_check.hpp"
#include <iostream>
int main() {
  using Check=jljwholebody_deploy::StickImuCheck;
  Check check;
  std::int64_t ns;
  Check::Gravity g;
  Check::Gyro w;
  auto result=Check::Result::Insufficient;
  while (std::cin >> ns >> g[0] >> g[1] >> g[2] >> w[0] >> w[1] >> w[2])
    result=check.sample(ns,g,w);
  if (!std::cin.eof()) return 2;
  std::cout << (result==Check::Result::Consistent ? "consistent" :
    result==Check::Result::Conflict ? "conflict" : "insufficient") << '\n';
}
