// Squall host render harness.
//
// Built twice: against stock Beads (-DSTOCK) and against Squall. Both builds
// render the same scripted performance (knob sweeps, CV, clocks, freeze, all
// four qualities, mono and stereo) and write the raw float output. With
// Squall's generators left on Random, the two outputs must match bit for bit.
//
// With --squall <generators> the Squall build assigns generators and writes
// a WAV for listening.
//
// Usage: render <out.raw|out.wav> [--squall TSSP] [--seconds N] [--media M]
//        [--branches N] [--mutation N] [--sonar N] [--pluck]
//   TSSP: one letter per parameter TIME SIZE SHAPE PITCH:
//         r = Random, b = Branch, e = Bend.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "stmlib/utils/random.h"
#include "stmlib/utils/gate_flags.h"

#ifdef STOCK
#include "beads/dsp/processor.h"
#else
#include "squall/dsp/processor.h"
#include "squall/dsp/squall_state.h"
#endif

using namespace beads;
using namespace stmlib;

static uint8_t delay_buffer_1[512 * 1024];
static uint8_t delay_buffer_2[256 * 1024];
static uint16_t reverb_buffer[32768];
static Processor processor;

struct Options {
  std::string out;
  std::string squall;
  float seconds;
  int media;  // -1: script cycles through all four.
  int branches;
  int mutation;
  int sonar;
  bool pluck;
  bool clocked;
  int bend_division;
  int bend_length;
  float density;
  float size;
};

static float Lfo(float t, float hz, float phase) {
  return 0.5f + 0.5f * sinf(2.0f * float(M_PI) * (hz * t + phase));
}

// Karplus-Strong plucks, a stand-in for Rings.
class Plucker {
 public:
  Plucker() : pos_(0), len_(200), noise_(12345u) {
    std::fill(line_, line_ + 2048, 0.0f);
  }
  void Pluck(float hz, float sr) {
    len_ = int(sr / hz);
    if (len_ > 2047) len_ = 2047;
    if (len_ < 8) len_ = 8;
    for (int i = 0; i < len_; ++i) {
      noise_ = noise_ * 1664525u + 1013904223u;
      line_[i] = (float(noise_ >> 8) / 16777216.0f - 0.5f) * 0.9f;
    }
    pos_ = 0;
  }
  float Next() {
    const int next = (pos_ + 1) % len_;
    const float y = line_[pos_];
    line_[pos_] = 0.4985f * (line_[pos_] + line_[next]);
    pos_ = next;
    return y;
  }
 private:
  float line_[2048];
  int pos_;
  int len_;
  uint32_t noise_;
};

int main(int argc, char** argv) {
  Options o;
  o.seconds = 40.0f;
  o.media = -1;
  o.branches = 3;
  o.mutation = 16;
  o.sonar = 0;
  o.pluck = false;
  o.clocked = false;
  o.bend_division = 2;
  o.bend_length = 0;
  o.density = -1.0f;
  o.size = -1.0f;
  if (argc < 2) {
    fprintf(stderr, "usage: render out [options]\n");
    return 1;
  }
  o.out = argv[1];
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--squall" && i + 1 < argc) o.squall = argv[++i];
    else if (a == "--seconds" && i + 1 < argc) o.seconds = atof(argv[++i]);
    else if (a == "--media" && i + 1 < argc) o.media = atoi(argv[++i]);
    else if (a == "--branches" && i + 1 < argc) o.branches = atoi(argv[++i]);
    else if (a == "--mutation" && i + 1 < argc) o.mutation = atoi(argv[++i]);
    else if (a == "--sonar" && i + 1 < argc) o.sonar = atoi(argv[++i]);
    else if (a == "--division" && i + 1 < argc) o.bend_division = atoi(argv[++i]);
    else if (a == "--length" && i + 1 < argc) o.bend_length = atoi(argv[++i]);
    else if (a == "--density" && i + 1 < argc) o.density = atof(argv[++i]);
    else if (a == "--size" && i + 1 < argc) o.size = atof(argv[++i]);
    else if (a == "--pluck") o.pluck = true;
    else if (a == "--clocked") o.clocked = true;
  }
  const bool listening = !o.squall.empty();

  uint8_t* buffers[3] = {
    delay_buffer_1, delay_buffer_1 + 256 * 1024, delay_buffer_2
  };
  Random::Seed(0x1234567u);
  processor.Init(buffers, reverb_buffer);

#ifndef STOCK
  SquallState squall;
  squall.SetDefaults();
  squall.branches = uint8_t(o.branches);
  squall.mutation = uint8_t(o.mutation);
  squall.sonar_source = uint8_t(o.sonar);
  squall.bend_division = uint8_t(o.bend_division);
  squall.bend_length = uint8_t(o.bend_length);
  for (size_t p = 0; p < 4 && p < o.squall.size(); ++p) {
    const char c = o.squall[p];
    squall.generator[p] = c == 'b'
        ? SQUALL_GENERATOR_BRANCH
        : (c == 'e' ? SQUALL_GENERATOR_BEND : SQUALL_GENERATOR_RANDOM);
  }
#endif

  FILE* fp = fopen(o.out.c_str(), "wb");
  if (!fp) {
    perror("fopen");
    return 1;
  }
  if (listening) {
    // Placeholder header, patched at the end.
    uint8_t header[44] = { 0 };
    fwrite(header, 1, 44, fp);
  }

  Plucker plucker;
  float t = 0.0f;
  int segment = -1;
  int media = 3;
  bool mono = false;
  uint32_t frames_written = 0;
  GateFlags previous_seed = GATE_FLAG_LOW;
  float clock_phase = 0.0f;
  float pluck_phase = 0.0f;
  float osc_phase = 0.0f;
  uint32_t noise = 1u;
  int pluck_note = 0;
  float peak = 0.0f;
  bool finite = true;

  while (t < o.seconds) {
    // The script changes quality and mono/stereo every 5 s.
    const int new_segment = int(t / 5.0f);
    if (new_segment != segment) {
      segment = new_segment;
      media = o.media >= 0 ? o.media : (segment % 4);
      mono = listening ? false : ((segment / 4) % 2) == 1;
      processor.Configure(Processor::Media(media), mono);
    }
    const float sr = processor.sample_rate();
    const size_t size = size_t(sr / 4000.0f);

    FloatFrame in[16];
    FloatFrame out[16];
    bool freeze[16];
    GateFlags seed[16];

    const bool seed_patched = listening ? o.clocked : (segment % 3) != 0;
    const float clock_hz = listening ? 4.0f : 3.0f + 2.0f * float(segment % 2);
    const bool frozen = !listening && Lfo(t, 0.031f, 0.2f) > 0.82f;

    for (size_t i = 0; i < size; ++i) {
      float l, r;
      if (o.pluck || listening) {
        pluck_phase += 2.5f / sr;
        if (pluck_phase >= 1.0f) {
          pluck_phase -= 1.0f;
          const float notes[5] = { 0.0f, 3.0f, 7.0f, 10.0f, 12.0f };
          plucker.Pluck(110.0f * powf(2.0f, notes[pluck_note % 5] / 12.0f), sr);
          ++pluck_note;
        }
        l = r = 0.6f * plucker.Next();
      } else {
        osc_phase += 220.0f / sr;
        if (osc_phase >= 1.0f) osc_phase -= 1.0f;
        noise = noise * 1664525u + 1013904223u;
        const float n = float(noise >> 8) / 16777216.0f - 0.5f;
        const float env = Lfo(t, 0.7f, 0.0f);
        l = 0.4f * (2.0f * osc_phase - 1.0f) * env + 0.1f * n;
        r = 0.4f * (1.0f - 2.0f * osc_phase) * (1.0f - env) + 0.1f * n;
      }
      in[i].l = l;
      in[i].r = r;
      freeze[i] = frozen;
      clock_phase += clock_hz / sr;
      bool high = false;
      if (clock_phase >= 1.0f) clock_phase -= 1.0f;
      high = clock_phase < 0.3f;
      previous_seed = seed[i] = ExtractGateFlags(previous_seed, high);
    }

    Parameters p;
    if (listening) {
      p.time.base = 0.35f;
      p.size.base = o.size >= 0.0f ? o.size : 0.55f;
      p.shape.base = 0.4f;
      p.pitch.base = 0.0f;
      p.time.attenuverter = -0.7f;
      p.size.attenuverter = -0.7f;
      p.shape.attenuverter = -0.7f;
      p.pitch.attenuverter = -0.6f;
      p.time.has_cv = p.size.has_cv = p.shape.has_cv = p.pitch.has_cv = false;
      p.time.cv = p.size.cv = p.shape.cv = p.pitch.cv = 0.0f;
    } else {
      p.time.base = Lfo(t, 0.05f, 0.0f);
      p.size.base = 0.95f * Lfo(t, 0.023f, 0.3f);
      p.shape.base = Lfo(t, 0.041f, 0.6f);
      p.pitch.base = 24.0f * (2.0f * Lfo(t, 0.017f, 0.1f) - 1.0f);
      const float a = 2.0f * Lfo(t, 0.013f, 0.0f) - 1.0f;
      p.time.attenuverter = a;
      p.size.attenuverter = -a;
      p.shape.attenuverter = a * 0.5f;
      p.pitch.attenuverter = -a * 0.8f;
      const bool cv = (segment % 2) == 1;
      p.time.has_cv = p.pitch.has_cv = cv;
      p.size.has_cv = p.shape.has_cv = !cv;
      p.time.cv = 0.5f * (2.0f * Lfo(t, 1.3f, 0.0f) - 1.0f);
      p.size.cv = 0.3f * (2.0f * Lfo(t, 0.9f, 0.5f) - 1.0f);
      p.shape.cv = 0.4f * Lfo(t, 0.4f, 0.1f);
      p.pitch.cv = 12.0f * (2.0f * Lfo(t, 0.2f, 0.3f) - 1.0f);
    }
    p.monophonic_mode = false;
#ifndef STOCK
    p.squall_fade_all = false;
#endif

    ModulatedParameter d;
    d.base = listening
        ? (o.density >= 0.0f ? o.density : (o.clocked ? 0.75f : 0.62f))
        : Lfo(t, 0.037f, 0.4f);
    d.cv = 0.0f;

    Processor::MixParameters m;
    m.feedback = listening ? 0.15f : 0.4f * Lfo(t, 0.021f, 0.0f);
    m.dry_wet = listening ? 0.8f : Lfo(t, 0.019f, 0.7f);
    m.reverb_amount = listening ? 0.35f : Lfo(t, 0.011f, 0.2f);
    m.output_gate = !listening && (segment % 5) == 4;

    SeedButtonState sb = SEED_BUTTON_STATE_LOCKED;

    processor.Process(
        sb,
        seed_patched ? seed : NULL,
        freeze,
        d, p, m,
#ifndef STOCK
        squall,
#endif
        in, out, size);

    for (size_t i = 0; i < size; ++i) {
      if (!std::isfinite(out[i].l) || !std::isfinite(out[i].r)) finite = false;
      peak = std::max(peak, std::max(fabsf(out[i].l), fabsf(out[i].r)));
    }
    if (listening) {
      for (size_t i = 0; i < size; ++i) {
        float l = out[i].l, r = out[i].r;
        l = std::min(1.0f, std::max(-1.0f, l));
        r = std::min(1.0f, std::max(-1.0f, r));
        // Resample-free: listening renders use a 48 kHz quality.
        int16_t s[2] = { int16_t(l * 32767.0f), int16_t(r * 32767.0f) };
        fwrite(s, sizeof(s), 1, fp);
        ++frames_written;
      }
    } else {
      fwrite(out, sizeof(FloatFrame), size, fp);
    }
    t += float(size) / sr;
  }

  if (listening) {
    const uint32_t data_bytes = frames_written * 4;
    uint8_t h[44];
    memcpy(h, "RIFF", 4);
    uint32_t v = 36 + data_bytes; memcpy(h + 4, &v, 4);
    memcpy(h + 8, "WAVEfmt ", 8);
    v = 16; memcpy(h + 16, &v, 4);
    uint16_t w = 1; memcpy(h + 20, &w, 2);
    w = 2; memcpy(h + 22, &w, 2);
    v = 48000; memcpy(h + 24, &v, 4);
    v = 48000 * 4; memcpy(h + 28, &v, 4);
    w = 4; memcpy(h + 32, &w, 2);
    w = 16; memcpy(h + 34, &w, 2);
    memcpy(h + 36, "data", 4);
    memcpy(h + 40, &data_bytes, 4);
    fseek(fp, 0, SEEK_SET);
    fwrite(h, 1, 44, fp);
  }
  fclose(fp);
  printf("peak %.3f finite %s\n", peak, finite ? "yes" : "NO");
  return finite ? 0 : 2;
}
