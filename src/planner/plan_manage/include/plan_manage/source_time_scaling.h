#pragma once
#include <bspline_opt/uniform_bspline.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace ego_planner {
// Geometry-only source proposals, never an executable handover.
inline double sourceTimeScale(UniformBspline curve, double max_velocity, double max_acceleration) {
  if (!std::isfinite(max_velocity) || !std::isfinite(max_acceleration) ||
      max_velocity <= 0.0 || max_acceleration <= 0.0)
    return std::numeric_limits<double>::infinity();
  const double velocity = curve.getDerivative().getControlPoint().cwiseAbs().maxCoeff();
  const double acceleration = curve.getDerivative().getDerivative().getControlPoint().cwiseAbs().maxCoeff();
  if (!std::isfinite(velocity) || !std::isfinite(acceleration))
    return std::numeric_limits<double>::infinity();
  return std::max(1.0, std::max(velocity / max_velocity, std::sqrt(acceleration / max_acceleration))) * (1.0 + 1e-8);
}
}
