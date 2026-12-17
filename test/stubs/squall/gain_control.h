#ifndef SQUALL_TEST_STUB_GAIN_CONTROL_H_
#define SQUALL_TEST_STUB_GAIN_CONTROL_H_
#include "stmlib/stmlib.h"
namespace beads {
class GainControl {
 public:
  void Restart() { ++restarts; }
  bool adjusting() const { return false; }
  uint8_t vu_meter() const { return 0; }
  int restarts = 0;
};
}  // namespace beads
#endif
