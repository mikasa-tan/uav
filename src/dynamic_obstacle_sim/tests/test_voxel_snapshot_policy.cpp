#include "plan_env/voxel_snapshot_policy.h"
#include <cassert>
#include <limits>

int main() {
  using plan_env_snapshot::classify;
  using plan_env_snapshot::validDepth;
  assert(classify(-2.01, -2, 1.4, false) == -1);
  assert(classify(-2, -2, 1.4, false) == 0);
  assert(classify(0.01, -2, 1.4, false) == -1);
  assert(classify(1.4, -2, 1.4, false) == 100);
  assert(classify(-1.4, -2, 1.4, true) == 100);  // First hit / virtual ceiling.
  assert(classify(std::numeric_limits<double>::quiet_NaN(), -2, 1.4, false) == -1);
  assert(!validDepth(0, 1000, .2, 5));
  assert(!validDepth(100, 1000, .2, 5));
  assert(!validDepth(6000, 1000, .2, 5));
  assert(validDepth(2000, 1000, .2, 5));
  return 0;
}
