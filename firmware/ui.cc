// Copyright 2018 Emilie Gillet.
//
// Author: Emilie Gillet (emilie.o.gillet@gmail.com)
// Author: Frédéric Meslin (fred@fredslab.net)
// Author: Oliver Rockstedt (info@sourcebox.de)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// 
// See http://creativecommons.org/licenses/MIT/ for more information.
//
// -----------------------------------------------------------------------------
//
// User interface

#include "squall/ui.h"

#include <algorithm>

#include "stmlib/system/system_clock.h"

#include "squall/background_buffer_backup.h"
#include "squall/calibrator.h"
#include "squall/gain_control.h"
#include "squall/settings.h"

namespace beads {

using namespace std;
using namespace stmlib;

// Squall pages close by themselves after this much time without a knob
// movement or a page change.
const uint32_t kSquallPageTimeout = 30000;  // ms
const uint32_t kSquallReseedFlash = 400;  // ms
const uint32_t kSquallBootFlash = 1200;  // ms

static const Leds::Color kSquallPagePalette[4] = {
  { 0, 0, 0 },
  { 0, 48, 255 },   // 1: Branch.
  { 255, 0, 0 },    // 2: Bend.
  { 0, 255, 0 },    // 3: Sonar, scale, clock.
};

static const Leds::Color kSquallGeneratorPalette[SQUALL_GENERATOR_LAST] = {
  { 192, 192, 208 },  // Random (stock).
  { 0, 48, 255 },     // Branch.
  { 255, 0, 0 },      // Bend.
};

/* static */
const uint32_t Ui::long_press_duration[SWITCH_LAST] = {
  4000, 4000, 1500, 0x7fffffff
};

void Ui::Init(
    Settings* settings,
    GainControl* gain_control,
    Calibrator* calibrator,
    BackgroundBufferBackup* background_buffer_backup) {
  leds_.Init();
  switches_.Init();
  
  system_clock.Init();
  
  settings_ = settings;
  gain_control_ = gain_control;
  calibrator_ = calibrator;
  background_buffer_backup_ = background_buffer_backup;
  
  mode_ = MODE_NORMAL;
  
  queue_.Init();
  
  fill(&press_time_[0], &press_time_[SWITCH_LAST], 0);
  fill(&ignore_release_[0], &ignore_release_[SWITCH_LAST], false);
  
  freeze_button_state_ = false;
  freeze_led_state_ = false;
  
  seed_button_state_ = false;
  seed_button_locked_ = true;
  seed_led_state_ = false;
  trim_flag_ = false;
  
  overwrite_reserve_ = 1.0f;
  
  for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
    assignable_cv_pot_[i].Init(1.0f, 0.0f);
  }
  for (int i = 0; i < 4; ++i) {
    attenurandomizer_pot_[i].Init(1.0f, 0.0f);
    attenurandomizer_pot_[i].ProcessControlRate(0.5f);  // Noon until read.
  }
  squall_page_ = 0;
  squall_page_time_ = 0;
  assigning_parameter_ = -1;
  reseed_time_ = 0;
  for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
    page_knob_moved_[i] = false;
    page_knob_reference_[i] = 0.0f;
  }
}

void Ui::Poll() {
  system_clock.Tick();
  switches_.Debounce();
  
  for (int i = 0; i < SWITCH_LAST; ++i) {
    Switch s = Switch(i);
    
    if (switches_.just_pressed(s)) {
      queue_.AddEvent(CONTROL_SWITCH, i, 0);
      press_time_[i] = system_clock.milliseconds();
      ignore_release_[i] = false;
    }
    
    if (switches_.pressed(s) && !ignore_release_[i]) {
      uint32_t pressed_time = system_clock.milliseconds() - press_time_[i];
      if (pressed_time >= long_press_duration[i]) {
        queue_.AddEvent(CONTROL_SWITCH, i, pressed_time);
        ignore_release_[i] = true;
      }
    }
    
    if (switches_.released(s) && !ignore_release_[i]) {
      queue_.AddEvent(
          CONTROL_SWITCH,
          i,
          system_clock.milliseconds() - press_time_[i] + 1);
      ignore_release_[i] = true;
    }
  }
  
  for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
    PotController* p = &assignable_cv_pot_[i];
    p->ProcessUIRate();
    if (p->editing_hidden_parameter()) {
      State* state = settings_->mutable_state();
      if (squall_page_) {
        // Squall pages own the three mix knobs while they are open. A value
        // is written when the knob really moves, so that a knob resting in
        // its hidden state neither keeps the pages open nor counts as an
        // edit.
        const float v = p->hidden_parameter();
        if (!page_knob_moved_[i] || fabsf(v - page_knob_reference_[i]) > 0.004f) {
          page_knob_moved_[i] = true;
          page_knob_reference_[i] = v;
          SetSquallPageValue(i, v);
          squall_page_time_ = system_clock.milliseconds();
        }
      } else if (switches_.pressed(SWITCH_MEDIA)) {
        // Big hack to prevent the long press detection to fire!
        press_time_[SWITCH_MEDIA] = system_clock.milliseconds();
        state->gain = 1.0f + p->hidden_parameter() * 255.0f;
      } else if (switches_.pressed(SWITCH_ASSIGN)) {
        state->assignable_cv_destination = 3;
        state->assignable_cv_amount[i] = p->hidden_parameter() * 256.0f;
      }
    }
  }

  // Squall: hold [M] and turn an attenurandomizer to pick the generator of
  // its parameter. Counter-clockwise third: Random (stock). Middle third:
  // Branch. Clockwise third: Bend.
  for (int i = 0; i < 4; ++i) {
    PotController* p = &attenurandomizer_pot_[i];
    p->ProcessUIRate();
    if (p->editing_hidden_parameter() && switches_.pressed(SWITCH_ASSIGN)) {
      const float v = 2.0f * p->hidden_parameter() - 1.0f;
      const uint8_t generator = v < -0.1f
          ? SQUALL_GENERATOR_RANDOM
          : (v > 0.1f ? SQUALL_GENERATOR_BEND : SQUALL_GENERATOR_BRANCH);
      SquallState* squall = &settings_->mutable_state()->squall;
      if (squall->generator[i] != generator) {
        squall->generator[i] = generator;
        if (squall_page_) {
          squall_page_time_ = system_clock.milliseconds();
        }
      }
      assigning_parameter_ = i;
    }
  }
  
  UpdateLeds();
}

void Ui::OpenSquallPages() {
  for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
    page_knob_moved_[i] = false;
    assignable_cv_pot_[i].Lock();
  }
  squall_page_time_ = system_clock.milliseconds();
  squall_page_ = 1;
}

void Ui::CloseSquallPages() {
  squall_page_ = 0;
  for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
    assignable_cv_pot_[i].Unlock();
  }
  settings_->SaveState();
}

void Ui::NextSquallPage() {
  // Re-arm the knobs first, so that the next page is never written with the
  // positions the knobs had on the previous one.
  for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
    assignable_cv_pot_[i].RearmHidden();
    page_knob_moved_[i] = false;
  }
  squall_page_time_ = system_clock.milliseconds();
  squall_page_ = squall_page_ % 3 + 1;
}

static inline uint8_t Pick(float value, int num_choices) {
  int choice = int(value * float(num_choices));
  CONSTRAIN(choice, 0, num_choices - 1);
  return uint8_t(choice);
}

void Ui::SetSquallPageValue(int knob, float value) {
  SquallState* s = &settings_->mutable_state()->squall;
  switch (squall_page_) {
    case 1:
      if (knob == 0) {
        s->branches = 1 + Pick(value, kSquallMaxBranches);
      } else if (knob == 1) {
        int mutation = int(value * 256.0f);
        CONSTRAIN(mutation, 0, 255);
        s->mutation = uint8_t(mutation);
      } else {
        s->path = Pick(value, SQUALL_PATH_LAST);
      }
      break;

    case 2:
      if (knob == 0) {
        s->bend_length = Pick(value, kSquallNumBendLengths);
      } else if (knob == 1) {
        s->bend_division = Pick(value, kSquallNumBendDivisions);
      } else {
        s->bend_pitch = Pick(value, kSquallNumBendPitchModes);
      }
      break;

    case 3:
      if (knob == 0) {
        s->sonar_source = Pick(value, SQUALL_SONAR_LAST);
      } else if (knob == 1) {
        s->set_scale(Pick(value, kSquallNumScales));
      } else {
        s->set_clock_rate(Pick(value, kSquallNumClockRates));
      }
      break;

    default:
      break;
  }
}

float Ui::SquallPageValue(int knob) const {
  const SquallState& s = settings_->state().squall;
  switch (squall_page_) {
    case 1:
      if (knob == 0) return float(s.branches - 1) / float(kSquallMaxBranches - 1);
      if (knob == 1) return float(s.mutation) / 255.0f;
      return float(s.path) / float(SQUALL_PATH_LAST - 1);

    case 2:
      if (knob == 0) return float(s.bend_length) / float(kSquallNumBendLengths - 1);
      if (knob == 1) return float(s.bend_division) / float(kSquallNumBendDivisions - 1);
      return float(s.bend_pitch) / float(kSquallNumBendPitchModes - 1);

    case 3:
      if (knob == 0) return float(s.sonar_source) / float(SQUALL_SONAR_LAST - 1);
      if (knob == 1) return float(s.scale()) / float(kSquallNumScales - 1);
      return float(s.clock_rate()) / float(kSquallNumClockRates - 1);

    default:
      return 0.0f;
  }
}

bool Ui::UpdateSquallLeds(int triangle) {
  const uint32_t now = system_clock.milliseconds();
  const SquallState& s = settings_->state().squall;
  const int assigning = assigning_parameter_;

  if (now < kSquallBootFlash) {
    // Three blue blinks at power-on: Squall is installed.
    leds_.set_media(
        kSquallGeneratorPalette[SQUALL_GENERATOR_BRANCH],
        ((now / 200) & 1) ? 0.0f : 1.0f);
  } else if (assigning >= 0 && assigning < 4 && switches_.pressed(SWITCH_ASSIGN)) {
    leds_.set_media(kSquallGeneratorPalette[s.generator[assigning]]);
  } else if (reseed_time_ && (now - reseed_time_) < kSquallReseedFlash) {
    leds_.set_media(
        kSquallGeneratorPalette[SQUALL_GENERATOR_BRANCH],
        (now & 64) ? 1.0f : 0.2f);
  } else if (squall_page_) {
    leds_.set_media(
        kSquallPagePalette[squall_page_],
        0.35f + 0.65f * float(triangle) / 255.0f);
  } else {
    return false;
  }

  if (squall_page_) {
    for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
      leds_.set(
          Led(LED_ASSIGN_1 + i),
          uint8_t(16.0f + 239.0f * SquallPageValue(i)));
    }
  }
  return true;
}

/* static */
const Leds::Color Ui::media_palette_[4] = {
  { 128, 0, 48 },
  { 255, 144, 0 },
  { 0, 255, 192 },
  { 192, 192, 208 },
};

void Ui::UpdateLeds() {
  leds_.Clear();
  
  int triangle = (system_clock.milliseconds() & 2047) >> 2;
  triangle = triangle >= 256 ? 511 - triangle : triangle;

  bool adjusting_manual_gain = switches_.pressed(SWITCH_MEDIA) && \
      assignable_cv_pot_[MIX_PARAMETER_FEEDBACK].editing_hidden_parameter();
  
  switch (mode_) {
    case MODE_PANIC:
      {
        bool blink = system_clock.milliseconds() & 64;
        for (int i = 0; i < LED_LAST; ++i) {
          leds_.set(Led(i), blink ? 255 : 0);
        }
      }
      break;
      
    case MODE_CALIBRATION_1:
    case MODE_CALIBRATION_2:
    case MODE_CALIBRATION_3:
    case MODE_CALIBRATION_4:
      {
        int channel = (int(mode_) - MODE_CALIBRATION_1) >> 1;
        int step = (int(mode_) - MODE_CALIBRATION_1) & 1;
        leds_.set(channel == 0 ? LED_FREEZE : LED_SEED, 255);
        leds_.set(LED_MEDIA_R, step == 1 ? 255 : 0);
        leds_.set(LED_MEDIA_G, step == 1 ? 255 : 255);
        leds_.set(LED_MEDIA_B, 0);
        leds_.set(LED_ASSIGN_1, triangle >> 2);
        leds_.set(LED_ASSIGN_2, triangle >> 2);
        leds_.set(LED_ASSIGN_3, triangle >> 2);
      }
      break;
    case MODE_DISPLAY_AUTOSAVE:
    case MODE_NORMAL:
      {
        const State& state = settings_->state();
        
        if (adjusting_manual_gain) {
          leds_.set_meter(0.05f + 0.95f * float(state.gain) / 256.0f);
        } else {
          Leds::Color media_color = media_palette_[state.media];
          const float brightness = overwrite_reserve_ * \
              (state.monophonic_mode ? 0.5f : 1.0f);
          leds_.set_media(media_color, brightness);
        }
        
        if (mode_ == MODE_DISPLAY_AUTOSAVE) {
          leds_.set(LED_FREEZE, state.disable_autosave ? 16 : 64);
        } else {
          leds_.set(LED_FREEZE,
              freeze_led_state_
                  ? (background_buffer_backup_->busy() ? 128 : 255)
                  : 0);
        }
        
        if (seed_button_locked_) {
          leds_.set(LED_SEED, (triangle * 3 >> 2) + 64);
        } else {
          leds_.set(
              LED_SEED,
              (seed_button_state_ || seed_led_state_) ? 255 : 0);
        }
        
        if (state.assignable_cv_destination == 3) {
          for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
            leds_.set(
                Led(LED_ASSIGN_1 + i),
                state.assignable_cv_amount[i] >> 1);
          }
        } else {
          leds_.set(Led(LED_ASSIGN_1 + state.assignable_cv_destination), 128);
        }

        if (mode_ == MODE_NORMAL && !adjusting_manual_gain) {
          UpdateSquallLeds(triangle);
        }
      }
      break;
      
    case MODE_FACTORY_TEST:
      for (int i = 0; i < LED_LAST; ++i) {
        leds_.set(Led(i), triangle);
      }
      break;
  }
  
  if (mode_ != MODE_FACTORY_TEST) {
    if (gain_control_->adjusting()) {
      leds_.set(LED_VU_METER, (system_clock.milliseconds() & 128) ? 128 : 0);
    } else {
      leds_.set(LED_VU_METER, gain_control_->vu_meter());
    }
  }
  leds_.Write();
}

void Ui::FlushEvents() {
  queue_.Flush();
}

void Ui::OnSwitchPressed(const Event& e) {
  // Combo
  //
  // SEED + FREEZE = seed lock.
  //
  if (switches_.pressed(SWITCH_SEED) && e.control_id == SWITCH_FREEZE) {
    seed_button_locked_ = true;
    seed_button_state_ = false;
    ignore_release_[SWITCH_SEED] = ignore_release_[SWITCH_FREEZE] = true;
    return;
  }
  
  // Combo
  //
  // Assign + SEED = toggle gate output mode.
  //
  if (switches_.pressed(SWITCH_ASSIGN) && e.control_id == SWITCH_SEED) {
    State* state = settings_->mutable_state();
    state->gate_output_mode = !state->gate_output_mode;
    settings_->SaveState();
    for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
      assignable_cv_pot_[i].Unlock();
    }
    ignore_release_[SWITCH_ASSIGN] = ignore_release_[SWITCH_SEED] = true;
    return;
  }

  // Combo
  //
  // Assign + FREEZE = toggle autosave.
  //
  if (switches_.pressed(SWITCH_ASSIGN) && e.control_id == SWITCH_FREEZE) {
    State* state = settings_->mutable_state();
    state->disable_autosave = !state->disable_autosave;
    settings_->SaveState();
    for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
      assignable_cv_pot_[i].Unlock();
    }
    mode_ = MODE_DISPLAY_AUTOSAVE;
    ignore_release_[SWITCH_ASSIGN] = ignore_release_[SWITCH_FREEZE] = true;
    return;
  }

  // Squall combo
  //
  // [A] + FREEZE = open or close the Squall pages.
  //
  if (switches_.pressed(SWITCH_MEDIA) && e.control_id == SWITCH_FREEZE) {
    // Pressing [A] locked the feedback knob: opening the pages keeps it
    // locked, closing them unlocks all three knobs.
    if (squall_page_) {
      CloseSquallPages();
    } else {
      OpenSquallPages();
    }
    ignore_release_[SWITCH_MEDIA] = ignore_release_[SWITCH_FREEZE] = true;
    return;
  }

  // Squall combo
  //
  // [A] + SEED = new Branch seed.
  //
  if (switches_.pressed(SWITCH_MEDIA) && e.control_id == SWITCH_SEED) {
    State* state = settings_->mutable_state();
    const uint32_t now = system_clock.milliseconds();
    uint8_t seed = uint8_t(state->squall.seed * 73u + 41u + (now & 0xffu));
    if (seed == state->squall.seed) {
      ++seed;
    }
    state->squall.seed = seed;
    settings_->SaveState();
    reseed_time_ = now ? now : 1;
    if (!squall_page_) {
      assignable_cv_pot_[0].Unlock();
    }
    ignore_release_[SWITCH_MEDIA] = ignore_release_[SWITCH_SEED] = true;
    return;
  }

#ifdef ENABLE_ADVANCED_FEATURES
  // Combo
  //
  // Media + SEED = toogle monophonic mode.
  //
  if (switches_.pressed(SWITCH_MEDIA) && e.control_id == SWITCH_SEED) {
    State* state = settings_->mutable_state();
    state->monophonic_mode = !state->monophonic_mode;
    settings_->SaveState();
    assignable_cv_pot_[0].Unlock();
    ignore_release_[SWITCH_MEDIA] = ignore_release_[SWITCH_SEED] = true;
    return;
  }

  // Combo
  //
  // Media + FREEZE = trim the buffer and unfreeze.
  //
  if (switches_.pressed(SWITCH_MEDIA) && \
      e.control_id == SWITCH_FREEZE) {
    trim_flag_ = true;
    freeze_button_state_ = false;
    assignable_cv_pot_[0].Unlock();
    ignore_release_[SWITCH_MEDIA] = ignore_release_[SWITCH_FREEZE] = true;
    return;
  }
#endif  // ENABLE_ADVANCED_FEATURES
  
  // Combo
  //
  // Assign + Media = calibration mode.
  //
  if ((e.control_id == SWITCH_ASSIGN && switches_.pressed(SWITCH_MEDIA)) || \
      (e.control_id == SWITCH_MEDIA && switches_.pressed(SWITCH_ASSIGN))) {
    if (squall_page_) {
      CloseSquallPages();
    }
    for (int i = 0; i < 4; ++i) {
      attenurandomizer_pot_[i].Unlock();
    }
    assigning_parameter_ = -1;
    mode_ = MODE_CALIBRATION_1;
    calibrator_->Start();
    for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
      assignable_cv_pot_[i].Unlock();
    }
    ignore_release_[SWITCH_MEDIA] = ignore_release_[SWITCH_ASSIGN] = true;
    return;
  }
  
  switch (e.control_id) {
    case SWITCH_FREEZE:
      freeze_button_state_ = !freeze_button_state_;
      break;

    case SWITCH_SEED:
      if (seed_button_locked_) {
        seed_button_locked_ = false;
      }
      seed_button_state_ = true;
      break;
      
    case SWITCH_MEDIA:
      assignable_cv_pot_[0].Lock();
      break;
      
    case SWITCH_ASSIGN:
      for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
        assignable_cv_pot_[i].Lock();
      }
      for (int i = 0; i < 4; ++i) {
        attenurandomizer_pot_[i].Lock();
      }
      assigning_parameter_ = -1;
      break;
    
    default:
      break;
  }
}

void Ui::NextCalibrationStep() {
  switch (mode_) {
    case MODE_CALIBRATION_1:
      calibrator_->CalibrateOffsets();
      calibrator_->Calibrate(CV_ADC_CHANNEL_PITCH, 0, 12.0f);
      mode_ = MODE_CALIBRATION_2;
      break;

    case MODE_CALIBRATION_2:
      mode_ = calibrator_->Calibrate(CV_ADC_CHANNEL_PITCH, 1, 36.0f)
          ? MODE_CALIBRATION_3
          : MODE_PANIC;
      break;

    case MODE_CALIBRATION_3:
      calibrator_->Calibrate(CV_ADC_CHANNEL_DENSITY, 0, 0.2f);
      mode_ = MODE_CALIBRATION_4;
      break;
    
    case MODE_CALIBRATION_4:
      mode_ = calibrator_->Calibrate(CV_ADC_CHANNEL_DENSITY, 1, 0.6f)
          ? MODE_NORMAL
          : MODE_PANIC;
      if (mode_ == MODE_NORMAL) {
        settings_->SavePersistentData();
      }
      break;
      
    default:
      break;
  }
}

void Ui::OnSwitchReleased(const Event& e) {
  switch (e.control_id) {
    case SWITCH_SEED:
      {
        if (uint32_t(e.data) >= long_press_duration[SWITCH_SEED]) {
          seed_button_locked_ = true;
        }
        seed_button_state_ = false;
      }
      break;

    case SWITCH_MEDIA:
      if (squall_page_) {
        // While the pages are open, [A] keeps its stock job (quality, and
        // auto-gain on a long press) but the feedback knob stays with the
        // page.
        State* state = settings_->mutable_state();
        if (uint32_t(e.data) >= long_press_duration[SWITCH_MEDIA]) {
          if (state->gain != 0) {
            state->gain = 0;
          }
          gain_control_->Restart();
        } else {
          state->media = (state->media + 3) % 4;
        }
        settings_->SaveState();
        squall_page_time_ = system_clock.milliseconds();
        break;
      }
      {
        if (!assignable_cv_pot_[0].editing_hidden_parameter()) {
          if (mode_ >= MODE_CALIBRATION_1 && mode_ <= MODE_CALIBRATION_4) {
            NextCalibrationStep();
          } else {
            if (uint32_t(e.data) >= long_press_duration[SWITCH_MEDIA]) {
              State* state = settings_->mutable_state();
              if (state->gain != 0) {
                state->gain = 0;
                settings_->SaveState();
              }
              gain_control_->Restart();
            } else {
              State* state = settings_->mutable_state();
              state->media = (state->media + 3) % 4;
              settings_->SaveState();
            }
          }
        } else {
          // Save the manual gain settings.
          settings_->SaveState();
        }
        assignable_cv_pot_[0].Unlock();
      }
      break;

    case SWITCH_ASSIGN:
      {
        bool attenurandomizer_touched = false;
        for (int i = 0; i < 4; ++i) {
          attenurandomizer_touched = attenurandomizer_touched || \
              attenurandomizer_pot_[i].editing_hidden_parameter();
          attenurandomizer_pot_[i].Unlock();
        }
        assigning_parameter_ = -1;

        if (squall_page_) {
          // Pages open: a plain press of [M] turns the page. The mix knobs
          // stay locked to the page.
          const bool page_edited = int32_t(
              squall_page_time_ - press_time_[SWITCH_ASSIGN]) > 0;
          if (!attenurandomizer_touched && !page_edited) {
            NextSquallPage();
          } else {
            squall_page_time_ = system_clock.milliseconds();
          }
          settings_->SaveState();
          break;
        }

        bool pot_touched = attenurandomizer_touched;
        for (int i = 0; i < MIX_PARAMETER_LAST; ++i) {
          pot_touched = pot_touched || \
              assignable_cv_pot_[i].editing_hidden_parameter();
          assignable_cv_pot_[i].Unlock();
        }
        if (!pot_touched) {
          State* state = settings_->mutable_state();
          state->assignable_cv_destination = \
              state->assignable_cv_destination == 3
                  ? 0
                  : ((state->assignable_cv_destination + 1) % 3);
        }
        settings_->SaveState();
      }
      break;

    default:
      break;
  }
}

void Ui::DoEvents() {
  while (queue_.available()) {
    Event e = queue_.PullEvent();
    if (e.control_type == CONTROL_SWITCH) {
      if (e.data == 0) {
        OnSwitchPressed(e);
      } else {
        OnSwitchReleased(e);
      }
    }
  }
  
  if (queue_.idle_time() > 1000 && (mode_ == MODE_PANIC || mode_ == MODE_DISPLAY_AUTOSAVE)) {
    mode_ = MODE_NORMAL;
  }

  if (squall_page_ && \
      (system_clock.milliseconds() - squall_page_time_) > kSquallPageTimeout) {
    CloseSquallPages();
  }

  if (queue_.idle_time() > 3000) {
    queue_.Touch();
  }
}

}  // namespace beads