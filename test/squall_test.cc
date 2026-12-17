// Squall host tests: modulator logic, knob controller, UI gestures (with
// driver stubs) and a fuzzed render of the full processor.
//
// Hardware is not tested here: these tests prove the logic on a PC.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "stmlib/system/system_clock.h"
#include "stmlib/utils/gate_flags.h"
#include "stmlib/utils/random.h"

#include "squall/dsp/processor.h"
#include "squall/dsp/squall_modulator.h"
#include "squall/dsp/squall_state.h"
#include "squall/pot_controller.h"

#define private public
#include "squall/ui.h"
#undef private
#include "squall/settings.h"
#include "squall/gain_control.h"
#include "squall/calibrator.h"
#include "squall/background_buffer_backup.h"

using namespace beads;
using namespace stmlib;

static int failures = 0;
static int checks = 0;

#define CHECK(cond, ...) do { \
  ++checks; \
  if (!(cond)) { \
    ++failures; \
    printf("FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
    printf(__VA_ARGS__); \
    printf("\n"); \
  } \
} while (0)

// -----------------------------------------------------------------------------

static bool InScale(int semitones, int scale) {
  static const uint16_t masks[kSquallNumScales] = {
    0x0fff, 0x0ab5, 0x05ad, 0x0295, 0x04a9, 0x0081, 0x0001
  };
  const int pc = ((semitones % 12) + 12) % 12;
  return masks[scale] & (1 << pc);
}

static void TestState() {
  SquallState s;
  memset(&s, 0, sizeof(s));
  CHECK(s.Sanitize(), "zeros must reset");
  CHECK(s.magic == kSquallMagic, "magic");
  for (int p = 0; p < 4; ++p) {
    CHECK(s.generator[p] == SQUALL_GENERATOR_RANDOM, "default generator %d", p);
  }
  CHECK(s.branches == 3 && s.scale() == 4 && s.clock_rate() == 2, "defaults");
  CHECK(!s.Sanitize(), "defaults are valid");
  s.generator[2] = 9;
  s.branches = 0;
  s.set_scale(12);
  CHECK(s.Sanitize(), "repairs");
  CHECK(s.generator[2] == 0 && s.branches == 3 && s.scale() == 4, "repaired");
  CHECK(sizeof(SquallState) == 14, "size");
}

static void TestQuantize() {
  for (int scale = 0; scale < kSquallNumScales; ++scale) {
    for (int i = -360; i <= 360; ++i) {
      const float x = float(i) * 0.1f;
      const float q = SquallQuantize(x, scale);
      CHECK(q == floorf(q), "integer %f", q);
      CHECK(InScale(int(q), scale), "scale %d x %f -> %f", scale, x, q);
      CHECK(fabsf(q - x) <= 6.5f, "scale %d x %f -> %f too far", scale, x, q);
    }
  }
  CHECK(SquallQuantize(4.4f, 0) == 4.0f, "chromatic rounds");
  CHECK(SquallQuantize(1.0f, 6) == 0.0f, "octaves");
  CHECK(SquallQuantize(10.0f, 6) == 12.0f, "octaves up");
  CHECK(SquallQuantize(5.0f, 5) == 7.0f, "fifths");
}

static SquallState BranchState(int branches, int mutation, int path) {
  SquallState s;
  s.SetDefaults();
  s.branches = uint8_t(branches);
  s.mutation = uint8_t(mutation);
  s.path = uint8_t(path);
  return s;
}

static void TestBranch() {
  // Same seed, same line.
  SquallBranch a, b;
  a.Init(); b.Init();
  a.Reseed(42); b.Reseed(42);
  SquallState s = BranchState(4, 0, SQUALL_PATH_FORWARD);
  for (int i = 0; i < 200; ++i) {
    float va[4], vb[4];
    a.Next(s, va); b.Next(s, vb);
    CHECK(memcmp(va, vb, sizeof(va)) == 0, "determinism step %d", i);
  }

  // No mutation: the whole tree repeats every 16 x branches steps.
  for (int n = 1; n <= 7; ++n) {
    for (int path = 0; path < SQUALL_PATH_RANDOM; ++path) {
      SquallBranch br;
      br.Init();
      br.Reseed(uint8_t(n * 11 + path));
      SquallState st = BranchState(n, 0, path);
      int period = 16 * n;
      if (path == SQUALL_PATH_PING_PONG && n > 2) period = 16 * (2 * n - 2);
      if (path == SQUALL_PATH_TRUNK && n > 1) period = 16 * 2 * (n - 1);
      std::vector<float> seq;
      for (int i = 0; i < period * 3; ++i) {
        float v[4];
        br.Next(st, v);
        for (int p = 0; p < 4; ++p) {
          CHECK(v[p] >= -1.0f && v[p] <= 1.0f, "range");
          seq.push_back(v[p]);
        }
      }
      bool repeats = true;
      for (int i = 0; i < period * 4 * 2; ++i) {
        if (seq[i] != seq[i + period * 4]) repeats = false;
      }
      CHECK(repeats, "n=%d path=%d must repeat every %d steps", n, path, period);
    }
  }

  // Branch order.
  {
    SquallBranch br;
    br.Init();
    SquallState st = BranchState(4, 0, SQUALL_PATH_PING_PONG);
    int expected[] = { 0, 1, 2, 3, 2, 1, 0, 1, 2, 3 };
    for (int k = 0; k < 10; ++k) {
      CHECK(br.branch() == expected[k], "ping-pong %d: %d", k, br.branch());
      for (int i = 0; i < 16; ++i) { float v[4]; br.Next(st, v); }
    }
    br.Reseed(3);
    st = BranchState(4, 0, SQUALL_PATH_TRUNK);
    int trunk[] = { 0, 1, 0, 2, 0, 3, 0, 1 };
    for (int k = 0; k < 8; ++k) {
      CHECK(br.branch() == trunk[k], "trunk %d: %d", k, br.branch());
      for (int i = 0; i < 16; ++i) { float v[4]; br.Next(st, v); }
    }
    br.Reseed(5);
    st = BranchState(5, 0, SQUALL_PATH_RANDOM);
    for (int k = 0; k < 200; ++k) {
      CHECK(br.branch() >= 0 && br.branch() < 5, "random range");
      float v[4]; br.Next(st, v);
    }
  }

  // Each branch is a transform of the trunk.
  {
    SquallBranch br;
    br.Init();
    br.Reseed(77);
    SquallState st = BranchState(7, 0, SQUALL_PATH_FORWARD);
    float trunk[16];
    for (int i = 0; i < 16; ++i) trunk[i] = br.base(SQUALL_PARAMETER_PITCH, i);
    for (int k = 0; k < 7; ++k) {
      for (int i = 0; i < 16; ++i) {
        float v[4];
        br.Next(st, v);
        const float want = SquallBranch::Sign(k) * \
            trunk[SquallBranch::SourceIndex(k, i)];
        CHECK(v[SQUALL_PARAMETER_PITCH] == want, "branch %d step %d", k, i);
      }
    }
  }

  // Full mutation: the pitch of the trunk changes at every step.
  {
    SquallBranch br;
    br.Init();
    br.Reseed(9);
    SquallState st = BranchState(1, 255, SQUALL_PATH_FORWARD);
    int changed = 0;
    for (int i = 0; i < 160; ++i) {
      const float before = br.base(SQUALL_PARAMETER_PITCH, i & 15);
      float v[4];
      br.Next(st, v);
      if (br.base(SQUALL_PARAMETER_PITCH, i & 15) != before) ++changed;
    }
    CHECK(changed >= 150, "full mutation changed %d of 160", changed);
  }
}

static void TestPotController() {
  PotController p;
  p.Init(1.0f, 0.0f);
  for (int i = 0; i < 10; ++i) { p.ProcessControlRate(0.5f); p.ProcessUIRate(); }
  CHECK(fabsf(p.main_parameter() - 0.5f) < 1e-6f, "tracking");
  p.Lock();
  p.ProcessControlRate(0.9f); p.ProcessUIRate();
  CHECK(p.editing_hidden_parameter(), "hidden after move");
  CHECK(fabsf(p.main_parameter() - 0.5f) < 1e-6f, "main held");
  // Page change: the knob must wait for a new movement.
  p.RearmHidden();
  p.ProcessControlRate(0.9f); p.ProcessUIRate();
  CHECK(!p.editing_hidden_parameter(), "rearmed waits");
  p.ProcessControlRate(0.95f); p.ProcessUIRate();
  CHECK(p.editing_hidden_parameter(), "rearmed edits after move");
  p.Unlock();
  p.ProcessControlRate(0.95f); p.ProcessUIRate();
  CHECK(fabsf(p.main_parameter() - 0.5f) < 1e-6f, "main kept after unlock");
  for (int i = 0; i < 200; ++i) {
    p.ProcessControlRate(0.95f - 0.002f * float(i)); p.ProcessUIRate();
  }
  CHECK(fabsf(p.main_parameter() - p.main_parameter()) < 1.0f, "sanity");
  CHECK(p.main_parameter() < 0.9f, "caught up toward the knob");
}

// -----------------------------------------------------------------------------
// Modulator.

static Parameters MakeParameters(float att) {
  Parameters p;
  p.time.base = 0.5f; p.size.base = 0.5f; p.shape.base = 0.5f;
  p.pitch.base = 3.0f;
  p.time.attenuverter = p.size.attenuverter = att;
  p.shape.attenuverter = p.pitch.attenuverter = att;
  p.time.has_cv = p.size.has_cv = p.shape.has_cv = p.pitch.has_cv = false;
  p.time.cv = p.size.cv = p.shape.cv = p.pitch.cv = 0.0f;
  p.monophonic_mode = false;
  p.squall_fade_all = false;
  return p;
}

struct ModRun {
  std::vector<TriggerGenerator::Output> t;
  std::vector<bool> sonar;
  int fades;
};

static ModRun RunModulator(
    SquallModulator* m,
    const SquallState& s,
    const Parameters& p,
    int samples,
    int trigger_interval,
    bool external_clock,
    int clock_interval) {
  ModRun r;
  r.fades = 0;
  const size_t block = 12;
  GateFlags previous = GATE_FLAG_LOW;
  for (int start = 0; start < samples; start += block) {
    TriggerGenerator::Output t[block];
    GateFlags seed[block];
    bool sonar[block];
    for (size_t i = 0; i < block; ++i) {
      const int n = start + int(i);
      t[i].trigger = trigger_interval > 0 && (n % trigger_interval) == 0;
      t[i].gate = t[i].trigger;
      t[i].fractional_sample = 0.25f;
      t[i].regularity = 1.0f;
      t[i].phase = 0.0f;
      // Garbage, as the stock trigger generator leaves it.
      memset(&t[i].mod, 0xa5, sizeof(t[i].mod));
      const bool high = external_clock && (n % clock_interval) < 100;
      previous = seed[i] = ExtractGateFlags(previous, high);
    }
    bool fade = false;
    m->Process(s, p, external_clock ? seed : NULL, 1, t, sonar, &fade, block);
    if (fade) ++r.fades;
    for (size_t i = 0; i < block; ++i) {
      r.t.push_back(t[i]);
      r.sonar.push_back(sonar[i]);
    }
  }
  return r;
}

static void TestModulatorStock() {
  // All Random, or a generator with the knob clockwise: triggers untouched.
  for (int case_ = 0; case_ < 2; ++case_) {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    float att = -0.8f;
    if (case_ == 1) {
      for (int p = 0; p < 4; ++p) s.generator[p] = SQUALL_GENERATOR_BRANCH;
      att = 0.6f;
    }
    Parameters p = MakeParameters(att);
    ModRun r = RunModulator(&m, s, p, 48000, 997, false, 0);
    int triggers = 0;
    bool untouched = true;
    for (size_t i = 0; i < r.t.size(); ++i) {
      const bool want = (i % 997) == 0;
      if (r.t[i].trigger != want) untouched = false;
      if (r.t[i].trigger) {
        // The player only reads the instructions of a trigger.
        if (r.t[i].mod.mask || r.t[i].mod.repeat || r.t[i].mod.reverse || \
            r.t[i].mod.max_duration != 0.0f) {
          untouched = false;
        }
        ++triggers;
        if (r.t[i].fractional_sample != 0.25f) untouched = false;
      }
    }
    CHECK(untouched, "case %d: stock trigger stream must be untouched", case_);
    CHECK(triggers == 49, "case %d: triggers %d", case_, triggers);
    CHECK(r.fades == 0, "no fades");
  }
}

static void TestModulatorBranchPitch() {
  for (int scale = 0; scale < kSquallNumScales; ++scale) {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.set_scale(uint8_t(scale));
    s.generator[SQUALL_PARAMETER_PITCH] = SQUALL_GENERATOR_BRANCH;
    Parameters p = MakeParameters(0.3f);
    p.pitch.attenuverter = -0.5f;  // 12 semitones.
    ModRun r = RunModulator(&m, s, p, 48000, 400, false, 0);
    int grains = 0;
    for (size_t i = 0; i < r.t.size(); ++i) {
      if (!r.t[i].trigger) continue;
      ++grains;
      const GrainMod& mod = r.t[i].mod;
      CHECK(mod.mask == (1 << SQUALL_PARAMETER_PITCH), "only pitch: %d", mod.mask);
      const float offset = mod.value[SQUALL_PARAMETER_PITCH] - 3.0f;
      CHECK(fabsf(offset) <= 12.0f + 6.0f, "offset %f", offset);
      CHECK(InScale(int(lroundf(offset)), scale), "scale %d offset %f", scale, offset);
    }
    CHECK(grains == 120, "grains %d", grains);
  }

  // The melody repeats: 3 branches x 16 steps, no mutation.
  {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.mutation = 0;
    s.generator[SQUALL_PARAMETER_PITCH] = SQUALL_GENERATOR_BRANCH;
    Parameters p = MakeParameters(0.0f);
    p.pitch.attenuverter = -1.0f;
    ModRun r = RunModulator(&m, s, p, 48 * 200 * 3, 200, false, 0);
    std::vector<float> notes;
    for (size_t i = 0; i < r.t.size(); ++i) {
      if (r.t[i].trigger) notes.push_back(r.t[i].mod.value[SQUALL_PARAMETER_PITCH]);
    }
    bool repeats = notes.size() >= 96;
    for (size_t i = 0; i + 48 < notes.size(); ++i) {
      if (notes[i] != notes[i + 48]) repeats = false;
    }
    CHECK(repeats, "melody repeats every 48 grains (%zu grains)", notes.size());
  }

  // Branch on TIME with CV: depth follows the CV.
  {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.generator[SQUALL_PARAMETER_TIME] = SQUALL_GENERATOR_BRANCH;
    Parameters p = MakeParameters(0.0f);
    p.time.attenuverter = -1.0f;
    p.time.has_cv = true;
    p.time.cv = 0.0f;
    ModRun r = RunModulator(&m, s, p, 4800, 100, false, 0);
    bool flat = true;
    for (size_t i = 0; i < r.t.size(); ++i) {
      if (r.t[i].trigger && r.t[i].mod.value[SQUALL_PARAMETER_TIME] != 0.5f) {
        flat = false;
      }
    }
    CHECK(flat, "no CV, no depth");
    p.time.cv = 0.4f;
    r = RunModulator(&m, s, p, 4800, 100, false, 0);
    float lo = 1.0f, hi = 0.0f;
    for (size_t i = 0; i < r.t.size(); ++i) {
      if (!r.t[i].trigger) continue;
      const float v = r.t[i].mod.value[SQUALL_PARAMETER_TIME];
      lo = std::min(lo, v); hi = std::max(hi, v);
    }
    CHECK(lo >= 0.1f - 1e-5f && hi <= 0.9f + 1e-5f && hi - lo > 0.2f,
          "CV depth 0.4: range %f..%f", lo, hi);
  }
}

static void TestModulatorBend() {
  // SHAPE: silence. Depth 1, one tick: every grain muted, fades at starts.
  {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.generator[SQUALL_PARAMETER_SHAPE] = SQUALL_GENERATOR_BEND;
    Parameters p = MakeParameters(0.0f);
    p.shape.attenuverter = -1.0f;
    ModRun r = RunModulator(&m, s, p, 48000 * 2, 500, false, 0);
    int grains = 0;
    for (size_t i = 12000; i < r.t.size(); ++i) {
      if (r.t[i].trigger) ++grains;
    }
    CHECK(grains == 0, "muted grains %d", grains);
    CHECK(r.fades >= 1, "fades %d", r.fades);
  }

  // SIZE: repeats. Internal clock 4 Hz = 12000 samples, 1/4 = 3000 samples.
  {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.bend_division = 2;
    s.generator[SQUALL_PARAMETER_SIZE] = SQUALL_GENERATOR_BEND;
    Parameters p = MakeParameters(0.0f);
    p.size.attenuverter = -1.0f;
    ModRun r = RunModulator(&m, s, p, 48000 * 2, 777, false, 0);
    std::vector<int> positions;
    int repeats = 0;
    bool capped = true;
    for (size_t i = 11990; i < r.t.size(); ++i) {
      if (!r.t[i].trigger) continue;
      positions.push_back(int(i));
      if (r.t[i].mod.repeat) ++repeats;
      if (fabsf(r.t[i].mod.max_duration - 3000.0f) > 1.0f) capped = false;
    }
    bool regular = positions.size() > 10;
    for (size_t k = 1; k < positions.size(); ++k) {
      // 3000 samples apart, with one sample of clock jitter at the tick.
      const int d = positions[k] - positions[k - 1];
      if (abs(d - 3000) > 1) regular = false;
    }
    // Four grains per tick: one fresh, three repeats.
    CHECK(repeats * 4 >= int(positions.size()) * 3 - 4, "3 repeats per tick");
    CHECK(regular, "repeats every 3000 samples (%zu triggers)", positions.size());
    if (!regular) {
      for (size_t k = 1; k < positions.size() && k < 12; ++k) {
        printf("  %d (+%d) repeat=%d\n", positions[k], positions[k] - positions[k - 1],
               r.t[positions[k]].mod.repeat);
      }
    }
    CHECK(repeats > 0 && capped, "repeat flags %d capped %d", repeats, capped);
  }

  // PITCH: octave jumps, direction modes.
  for (int mode = 0; mode < 3; ++mode) {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.bend_pitch = uint8_t(mode);
    s.generator[SQUALL_PARAMETER_PITCH] = SQUALL_GENERATOR_BEND;
    Parameters p = MakeParameters(0.0f);
    p.pitch.attenuverter = -1.0f;
    ModRun r = RunModulator(&m, s, p, 48000 * 3, 300, false, 0);
    int up = 0, down = 0, other = 0;
    for (size_t i = 12000; i < r.t.size(); ++i) {
      if (!r.t[i].trigger) continue;
      const float v = r.t[i].mod.value[SQUALL_PARAMETER_PITCH];
      if (v == 15.0f) ++up;
      else if (v == -9.0f) ++down;
      else ++other;
    }
    CHECK(other == 0, "mode %d other %d", mode, other);
    if (mode == 0) CHECK(up == 0 && down > 0, "down only");
    if (mode == 2) CHECK(down == 0 && up > 0, "up only");
    if (mode == 1) CHECK(up > 0 && down > 0, "both");
  }

  // Probability follows depth (1-tick events: one roll per tick).
  {
    SquallModulator m;
    m.Init();
    SquallState s;
    s.SetDefaults();
    s.set_clock_rate(3);  // 8 Hz.
    s.sonar_source = SQUALL_SONAR_BEND;
    s.generator[SQUALL_PARAMETER_TIME] = SQUALL_GENERATOR_BEND;
    Parameters p = MakeParameters(0.0f);
    p.time.attenuverter = -0.3f;
    ModRun r = RunModulator(&m, s, p, 48000 * 250, 0, false, 0);
    int starts = 0;
    for (size_t i = 1; i < r.sonar.size(); ++i) {
      if (r.sonar[i] && !r.sonar[i - 1]) ++starts;
    }
    const float ratio = float(starts) / 2000.0f;
    CHECK(fabsf(ratio - 0.3f) < 0.04f, "event rate %f", ratio);
  }
}

static void TestSonarAndClock() {
  // External clock: one Sonar pulse per edge, 10 ms long.
  SquallModulator m;
  m.Init();
  SquallState s;
  s.SetDefaults();
  s.sonar_source = SQUALL_SONAR_CLOCK;
  Parameters p = MakeParameters(0.0f);
  ModRun r = RunModulator(&m, s, p, 48000, 0, true, 6000);
  int pulses = 0, high = 0;
  for (size_t i = 0; i < r.sonar.size(); ++i) {
    if (r.sonar[i]) ++high;
    if (r.sonar[i] && (i == 0 || !r.sonar[i - 1])) ++pulses;
  }
  CHECK(pulses == 8, "pulses %d", pulses);
  CHECK(abs(high - 8 * 480) <= 8, "pulse length %d", high);

  // Branch pattern: pulses only on grains whose Branch pitch is positive.
  SquallModulator m2;
  m2.Init();
  s.sonar_source = SQUALL_SONAR_BRANCH;
  s.mutation = 0;
  ModRun r2 = RunModulator(&m2, s, p, 48000, 1000, false, 0);
  SquallBranch reference;
  reference.Init();
  int mismatches = 0;
  for (size_t i = 0; i < r2.t.size(); ++i) {
    if (!r2.t[i].trigger) continue;
    float v[4];
    reference.Next(s, v);
    const bool pulse = r2.sonar[i];
    if (pulse != (v[SQUALL_PARAMETER_PITCH] > 0.0f)) ++mismatches;
  }
  CHECK(mismatches == 0, "branch pattern mismatches %d", mismatches);
}

// -----------------------------------------------------------------------------
// UI with driver stubs.

static Settings settings;
static GainControl gain_control;
static Calibrator calibrator;
static BackgroundBufferBackup backup;
static Ui ui;
static float knobs[3] = { 0.5f, 0.5f, 0.5f };
static float attens[4] = { -0.6f, -0.6f, -0.6f, -0.6f };
static float dsp_attens[4];

static void Run(int ms) {
  for (int i = 0; i < ms; ++i) {
    for (int k = 0; k < 4; ++k) {  // 4 audio blocks per ms.
      for (int j = 0; j < 3; ++j) ui.ProcessPot(Ui::MixParameter(j), knobs[j]);
      for (int j = 0; j < 4; ++j) {
        dsp_attens[j] = ui.ProcessAttenurandomizer(j, attens[j]);
      }
    }
    ui.Poll();
    ui.DoEvents();
  }
}

static void Set(Switch s, bool v) {
  const_cast<Switches&>(ui.switches()).set(s, v);
}

static void Press(Switch s) {
  Set(s, true); Run(50); Set(s, false); Run(50);
}

static void TestUi() {
  settings.Init();
  ui.Init(&settings, &gain_control, &calibrator, &backup);
  Run(100);
  CHECK(ui.leds_.intensity(LED_MEDIA_B) == 255 && ui.leds_.intensity(LED_MEDIA_R) == 0,
        "boot blink");
  Run(1200);
  const SquallState& sq = settings.state().squall;
  CHECK(ui.squall_page() == 0, "pages closed");

  // Stock: a tap on [M] cycles the CV destination.
  Press(SWITCH_ASSIGN);
  CHECK(settings.state().assignable_cv_destination == 1, "destination cycles");

  // Open the pages: [A] + FREEZE.
  const int saves = settings.saves;
  Set(SWITCH_MEDIA, true); Run(50);
  Press(SWITCH_FREEZE);
  Set(SWITCH_MEDIA, false); Run(50);
  CHECK(ui.squall_page() == 1, "page 1 open");
  CHECK(settings.state().media == 3, "quality unchanged");
  CHECK(!settings.state().frozen && !ui.freeze_button_state(), "no freeze");
  CHECK(ui.leds_.intensity(LED_MEDIA_B) > ui.leds_.intensity(LED_MEDIA_R), "blue");

  // Page 1, J: branches. The feedback value stays.
  knobs[0] = 0.95f; Run(50);
  CHECK(sq.branches == 7, "branches %d", sq.branches);
  CHECK(fabsf(ui.mix_parameter(Ui::MIX_PARAMETER_FEEDBACK) - 0.5f) < 1e-4f,
        "feedback held %f", ui.mix_parameter(Ui::MIX_PARAMETER_FEEDBACK));
  knobs[1] = 0.0f; Run(50);
  CHECK(sq.mutation == 0, "mutation %d", sq.mutation);

  // [M] turns the page; page 2 is not written with page 1's knob positions.
  const uint8_t length_before = sq.bend_length;
  Press(SWITCH_ASSIGN);
  CHECK(ui.squall_page() == 2, "page 2 (%d)", ui.squall_page());
  Run(200);
  CHECK(sq.bend_length == length_before, "bend length kept %d", sq.bend_length);
  CHECK(settings.state().assignable_cv_destination == 1, "destination kept");
  knobs[0] = 0.1f; Run(50);
  CHECK(sq.bend_length == 0, "bend length edited %d", sq.bend_length);
  Press(SWITCH_ASSIGN);
  CHECK(ui.squall_page() == 3, "page 3");
  knobs[1] = 0.99f; Run(50);
  CHECK(sq.scale() == 6, "scale %d", sq.scale());
  Press(SWITCH_ASSIGN);
  CHECK(ui.squall_page() == 1, "back to page 1");

  // Holding [M] while turning a page knob does not turn the page.
  Set(SWITCH_ASSIGN, true); Run(30);
  knobs[2] = 0.9f; Run(30);
  Set(SWITCH_ASSIGN, false); Run(30);
  CHECK(ui.squall_page() == 1, "page kept after edit with [M] held");
  CHECK(sq.path == SQUALL_PATH_RANDOM, "path %d", sq.path);

  // [A] still changes quality while the pages are open.
  Press(SWITCH_MEDIA);
  CHECK(settings.state().media == 2, "quality %d", settings.state().media);
  CHECK(ui.squall_page() == 1, "pages still open");
  CHECK(fabsf(ui.mix_parameter(Ui::MIX_PARAMETER_FEEDBACK) - 0.5f) < 1e-4f,
        "feedback still held");

  // Close: [A] + FREEZE. Saved. Feedback catches up only when moved.
  Set(SWITCH_MEDIA, true); Run(50);
  Press(SWITCH_FREEZE);
  Set(SWITCH_MEDIA, false); Run(50);
  CHECK(ui.squall_page() == 0, "closed");
  CHECK(settings.saves > saves, "saved");
  CHECK(settings.state().media == 2, "quality unchanged by combo");
  CHECK(fabsf(ui.mix_parameter(Ui::MIX_PARAMETER_FEEDBACK) - 0.5f) < 1e-4f,
        "feedback still held after close");
  // Stock catch-up: the value follows the knob's direction and meets it at
  // the end of the travel.
  for (int i = 0; i <= 100; ++i) { knobs[0] = 0.1f + 0.009f * float(i); Run(5); }
  for (int i = 0; i <= 50; ++i) { knobs[0] = 1.0f - 0.01f * float(i); Run(5); }
  CHECK(fabsf(ui.mix_parameter(Ui::MIX_PARAMETER_FEEDBACK) - knobs[0]) < 0.02f,
        "feedback caught up %f vs %f",
        ui.mix_parameter(Ui::MIX_PARAMETER_FEEDBACK), knobs[0]);

  // Timeout.
  Set(SWITCH_MEDIA, true); Run(50);
  Press(SWITCH_FREEZE);
  Set(SWITCH_MEDIA, false); Run(50);
  CHECK(ui.squall_page() == 1, "reopened");
  Run(29000);
  CHECK(ui.squall_page() == 1, "still open at 29 s");
  Run(2000);
  CHECK(ui.squall_page() == 0, "closed after 30 s");

  // Assign generators: hold [M], turn TIME's attenurandomizer to the middle.
  const uint8_t destination = settings.state().assignable_cv_destination;
  Set(SWITCH_ASSIGN, true); Run(30);
  attens[0] = 0.0f; Run(30);
  CHECK(sq.generator[SQUALL_PARAMETER_TIME] == SQUALL_GENERATOR_BRANCH,
        "TIME -> Branch (%d)", sq.generator[0]);
  CHECK(fabsf(dsp_attens[0] + 0.6f) < 1e-3f, "DSP sees the old value %f",
        dsp_attens[0]);
  CHECK(ui.leds_.intensity(LED_MEDIA_B) == 255, "Branch colour");
  attens[3] = 0.9f; Run(30);
  CHECK(sq.generator[SQUALL_PARAMETER_PITCH] == SQUALL_GENERATOR_BEND, "PITCH -> Bend");
  Set(SWITCH_ASSIGN, false); Run(30);
  CHECK(settings.state().assignable_cv_destination == destination,
        "destination not cycled by an assignment");
  CHECK(fabsf(dsp_attens[0] + 0.6f) < 1e-3f, "value held until moved");
  Set(SWITCH_ASSIGN, true); Run(30);
  attens[3] = -0.95f; Run(30);
  Set(SWITCH_ASSIGN, false); Run(30);
  CHECK(sq.generator[SQUALL_PARAMETER_PITCH] == SQUALL_GENERATOR_RANDOM,
        "PITCH back to Random");

  // Reseed: [A] + SEED. Seed button stays locked, quality unchanged.
  const uint8_t seed = sq.seed;
  const uint8_t media = settings.state().media;
  Set(SWITCH_MEDIA, true); Run(50);
  Press(SWITCH_SEED);
  Set(SWITCH_MEDIA, false); Run(50);
  CHECK(sq.seed != seed, "new seed");
  CHECK(settings.state().media == media, "quality unchanged by reseed");
  CHECK(ui.seed_button_locked(), "seed still latched");

  // Stock combos still work.
  const uint8_t gate = settings.state().gate_output_mode;
  Set(SWITCH_ASSIGN, true); Run(30); Press(SWITCH_SEED); Set(SWITCH_ASSIGN, false); Run(30);
  CHECK(settings.state().gate_output_mode != gate, "[M] + SEED toggles the gate");
  const uint8_t autosave = settings.state().disable_autosave;
  Set(SWITCH_ASSIGN, true); Run(30); Press(SWITCH_FREEZE); Set(SWITCH_ASSIGN, false); Run(1500);
  CHECK(settings.state().disable_autosave != autosave, "[M] + FREEZE autosave");

  // Calibration closes the pages.
  Set(SWITCH_MEDIA, true); Run(50); Press(SWITCH_FREEZE); Set(SWITCH_MEDIA, false); Run(50);
  CHECK(ui.squall_page() == 1, "open before calibration");
  Set(SWITCH_ASSIGN, true); Run(30); Press(SWITCH_MEDIA); Set(SWITCH_ASSIGN, false); Run(30);
  CHECK(ui.squall_page() == 0 && calibrator.starts == 1, "calibration closes pages");
}

// -----------------------------------------------------------------------------
// Fuzzed render through the whole processor.

static uint8_t delay_buffer_1[512 * 1024];
static uint8_t delay_buffer_2[256 * 1024];
static uint16_t reverb_buffer[32768];
static Processor processor;

static void TestFuzz() {
  uint8_t* buffers[3] = {
    delay_buffer_1, delay_buffer_1 + 256 * 1024, delay_buffer_2
  };
  processor.Init(buffers, reverb_buffer);
  SquallRandom r;
  r.Seed(99);
  float peak = 0.0f;
  bool finite = true;
  int blocks = 0;
  for (int scene = 0; scene < 64; ++scene) {
    const int media = scene % 4;
    processor.Configure(Processor::Media(media), (scene / 4) % 2);
    SquallState s;
    s.SetDefaults();
    for (int p = 0; p < 4; ++p) s.generator[p] = uint8_t(r.Next() % 3);
    s.branches = uint8_t(1 + r.Next() % 7);
    s.mutation = uint8_t(r.Next() % 256);
    s.path = uint8_t(r.Next() % 4);
    s.bend_length = uint8_t(r.Next() % 4);
    s.bend_division = uint8_t(r.Next() % 6);
    s.bend_pitch = uint8_t(r.Next() % 3);
    s.sonar_source = uint8_t(r.Next() % 4);
    s.set_scale(uint8_t(r.Next() % 7));
    s.set_clock_rate(uint8_t(r.Next() % 4));
    s.seed = uint8_t(r.Next());
    Parameters p;
    p.time.base = r.NextFloat(); p.size.base = r.NextFloat();
    p.shape.base = r.NextFloat(); p.pitch.base = 48.0f * r.NextFloat() - 24.0f;
    p.time.attenuverter = r.NextCentered(); p.size.attenuverter = r.NextCentered();
    p.shape.attenuverter = r.NextCentered(); p.pitch.attenuverter = r.NextCentered();
    p.time.has_cv = r.Next() & 1; p.size.has_cv = r.Next() & 1;
    p.shape.has_cv = r.Next() & 1; p.pitch.has_cv = r.Next() & 1;
    p.time.cv = 1.6f * r.NextCentered(); p.size.cv = 1.6f * r.NextCentered();
    p.shape.cv = 1.6f * r.NextCentered(); p.pitch.cv = 60.0f * r.NextCentered();
    p.monophonic_mode = false;
    p.squall_fade_all = false;
    ModulatedParameter d;
    d.base = r.NextFloat();
    d.cv = 0.0f;
    Processor::MixParameters m;
    m.feedback = r.NextFloat();
    m.dry_wet = r.NextFloat();
    m.reverb_amount = r.NextFloat();
    m.output_gate = r.Next() & 1;
    const bool clocked = r.Next() & 1;
    const bool frozen = (r.Next() % 4) == 0;
    const float sr = processor.sample_rate();
    const size_t size = size_t(sr / 4000.0f);
    GateFlags previous = GATE_FLAG_LOW;
    for (int b = 0; b < 4000; ++b) {
      FloatFrame in[16], out[16];
      bool freeze[16];
      GateFlags seed[16];
      for (size_t i = 0; i < size; ++i) {
        in[i].l = 0.5f * r.NextCentered();
        in[i].r = 0.5f * sinf(float(b * size + i) * 0.03f);
        freeze[i] = frozen;
        const bool high = ((b * size + i) % 9000) < 400;
        previous = seed[i] = ExtractGateFlags(previous, high);
      }
      processor.Process(
          SEED_BUTTON_STATE_LOCKED, clocked ? seed : NULL, freeze,
          d, p, m, s, in, out, size);
      ++blocks;
      for (size_t i = 0; i < size; ++i) {
        if (!std::isfinite(out[i].l) || !std::isfinite(out[i].r)) finite = false;
        peak = std::max(peak, std::max(fabsf(out[i].l), fabsf(out[i].r)));
      }
    }
  }
  CHECK(finite, "output finite");
  CHECK(peak <= 1.01f, "peak %f", peak);
  printf("fuzz: %d blocks, peak %.3f\n", blocks, peak);
}

int main() {
  TestState();
  TestQuantize();
  TestBranch();
  TestPotController();
  TestModulatorStock();
  TestModulatorBranchPitch();
  TestModulatorBend();
  TestSonarAndClock();
  TestUi();
  TestFuzz();
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
