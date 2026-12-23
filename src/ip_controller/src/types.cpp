#include "ip_controller/types.hpp"

#include <cmath>

namespace ip_controller
{

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace ip_controller
