// Host stub of Beads settings: same State layout, saves counted in memory.
#ifndef SQUALL_TEST_STUB_SETTINGS_H_
#define SQUALL_TEST_STUB_SETTINGS_H_
#include "stmlib/stmlib.h"
#include "squall/dsp/squall_state.h"
namespace beads {
struct State {
  uint8_t media;
  uint8_t assignable_cv_destination;
  uint8_t assignable_cv_amount[3];
  uint8_t gain;
  uint8_t gate_output_mode;
  uint8_t frozen;
  uint8_t disable_autosave;
  uint8_t monophonic_mode;
  SquallState squall;
};
static_assert(sizeof(State) == 24, "State must keep its stock size");
class Settings {
 public:
  void Init() {
    state_.media = 3; state_.assignable_cv_destination = 0;
    state_.assignable_cv_amount[0] = 255; state_.assignable_cv_amount[1] = 0;
    state_.assignable_cv_amount[2] = 128; state_.gain = 0;
    state_.gate_output_mode = 0; state_.frozen = 0; state_.disable_autosave = 0;
    state_.monophonic_mode = 0; state_.squall.SetDefaults(); saves = 0;
  }
  void SaveState() { state_.squall.Sanitize(); ++saves; }
  void SavePersistentData() { }
  State* mutable_state() { return &state_; }
  const State& state() const { return state_; }
  int saves;
 private:
  State state_;
};
}  // namespace beads
#endif
