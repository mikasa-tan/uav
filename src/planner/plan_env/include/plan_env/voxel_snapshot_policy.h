#pragma once
#include <cmath>
#include <cstdint>

namespace plan_env_snapshot {
inline int8_t classify(double log_odds, double minimum, double occupied, bool forbidden) {
  if (forbidden) return 100;
  if (!std::isfinite(log_odds)) return -1;
  if (log_odds >= occupied) return 100;
  if (log_odds < minimum || log_odds > 0.0) return -1;
  return 0;
}

inline bool validDepth(uint16_t raw, double scale, double minimum, double maximum) {
  const double depth = raw / scale;
  return raw != 0 && std::isfinite(depth) && depth >= minimum && depth <= maximum;
}
}  // namespace plan_env_snapshot
