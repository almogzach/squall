// Host stub of the Beads switches driver, for UI tests. The test sets the
// physical state with set(); Debounce() derives the edges.
#ifndef SQUALL_TEST_STUB_SWITCHES_H_
#define SQUALL_TEST_STUB_SWITCHES_H_
#include "stmlib/stmlib.h"
namespace beads {
enum Switch { SWITCH_FREEZE, SWITCH_SEED, SWITCH_MEDIA, SWITCH_ASSIGN, SWITCH_LAST };
class Switches {
 public:
  void Init() {
    for (int i = 0; i < SWITCH_LAST; ++i) { physical_[i] = now_[i] = before_[i] = false; }
  }
  void Debounce() {
    for (int i = 0; i < SWITCH_LAST; ++i) { before_[i] = now_[i]; now_[i] = physical_[i]; }
  }
  bool released(Switch s) const { return before_[s] && !now_[s]; }
  bool just_pressed(Switch s) const { return !before_[s] && now_[s]; }
  bool pressed(Switch s) const { return now_[s]; }
  bool pressed_immediate(Switch s) const { return physical_[s]; }
  void set(Switch s, bool v) { physical_[s] = v; }
 private:
  bool physical_[SWITCH_LAST];
  bool now_[SWITCH_LAST];
  bool before_[SWITCH_LAST];
};
}  // namespace beads
#endif
