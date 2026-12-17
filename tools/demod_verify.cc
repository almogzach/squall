// Decodes a Beads/Squall firmware update WAV the way the Beads bootloader
// does, with the same QPSK demodulator and packet decoder sources, and checks
// the result against the firmware image.
//
// The bootloader stops listening while it erases and programs flash, so this
// tool drops the audio for a configurable time after each 64 KB block (longer
// when the block starts a new 128 KB sector), then resyncs on the carrier
// exactly like bootloader.cc. It also checks that the end of the transmission
// is only detected after the last block.
//
// Build (from eurorack/):
//   g++ -O2 -I. -o build/demod_verify ../tools/demod_verify.cc \
//       stm_audio_bootloader/qpsk/demodulator.cc \
//       stm_audio_bootloader/qpsk/packet_decoder.cc
// Usage:
//   demod_verify <update.wav> <image.bin> <gain> [erase_stall_s] [write_stall_s]

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "stm_audio_bootloader/qpsk/demodulator.h"
#include "stm_audio_bootloader/qpsk/packet_decoder.h"

using namespace stm_audio_bootloader;

const double kSampleRate = 48000.0;
const double kModulationRate = 6000.0;
const double kBitRate = 12000.0;
const uint32_t kStartAddress = 0x08020000;
const uint32_t kBlockSize = 0x10000;
const uint32_t kSectorSize = 0x20000;
const int kCodecBlock = 12;

static std::vector<int16_t> ReadWav(const char* path) {
  std::vector<int16_t> samples;
  FILE* fp = fopen(path, "rb");
  if (!fp) { perror(path); exit(2); }
  uint8_t header[12];
  if (fread(header, 1, 12, fp) != 12 || memcmp(header, "RIFF", 4) ||
      memcmp(header + 8, "WAVE", 4)) {
    fprintf(stderr, "not a WAV\n");
    exit(2);
  }
  uint16_t channels = 0, bits = 0;
  uint32_t rate = 0;
  while (true) {
    uint8_t chunk[8];
    if (fread(chunk, 1, 8, fp) != 8) break;
    uint32_t size;
    memcpy(&size, chunk + 4, 4);
    if (!memcmp(chunk, "fmt ", 4)) {
      std::vector<uint8_t> fmt(size);
      if (fread(fmt.data(), 1, size, fp) != size) exit(2);
      memcpy(&channels, &fmt[2], 2);
      memcpy(&rate, &fmt[4], 4);
      memcpy(&bits, &fmt[14], 2);
    } else if (!memcmp(chunk, "data", 4)) {
      if (channels != 1 || bits != 16 || rate != 48000) {
        fprintf(stderr, "expected 48 kHz 16-bit mono, got %u Hz %u bits %u ch\n",
                rate, bits, channels);
        exit(2);
      }
      samples.resize(size / 2);
      if (fread(samples.data(), 2, samples.size(), fp) != samples.size()) {
        fprintf(stderr, "short data\n");
        exit(2);
      }
      break;
    } else {
      fseek(fp, size, SEEK_CUR);
    }
  }
  fclose(fp);
  return samples;
}

int main(int argc, char** argv) {
  if (argc < 4) {
    fprintf(stderr, "usage: demod_verify wav bin gain [erase_stall_s] [write_stall_s]\n");
    return 2;
  }
  std::vector<int16_t> wav = ReadWav(argv[1]);
  FILE* fp = fopen(argv[2], "rb");
  if (!fp) { perror(argv[2]); return 2; }
  std::vector<uint8_t> image;
  int c;
  while ((c = fgetc(fp)) != EOF) image.push_back(uint8_t(c));
  fclose(fp);
  const size_t padded = (image.size() + kBlockSize - 1) / kBlockSize * kBlockSize;
  image.resize(padded, 0xff);

  const float gain = atof(argv[3]);
  const double erase_stall = argc > 4 ? atof(argv[4]) : 2.0;
  const double write_stall = argc > 5 ? atof(argv[5]) : 0.05;

  static PacketDecoder decoder;
  static Demodulator demodulator;
  decoder.Init(20000, true);
  demodulator.Init(
      kModulationRate / kSampleRate * 4294967296.0,
      kSampleRate / kModulationRate,
      2.0 * kSampleRate / kBitRate);
  demodulator.SyncCarrier(true);
  decoder.Reset();

  std::vector<uint8_t> flash;
  std::vector<uint8_t> rx(kBlockSize);
  uint32_t current_address = kStartAddress;
  uint32_t packet_index = 0;
  const uint32_t packets_per_block = kBlockSize / kPacketSize;
  size_t skip = 0;
  bool done = false;
  const char* failure = NULL;
  size_t position = 0;

  for (size_t n = 0; n < wav.size() && !done && !failure; ++n) {
    position = n;
    if (skip) {
      --skip;
      if (!skip) {
        decoder.Reset();
        demodulator.SyncCarrier(false);
      }
      continue;
    }
    int32_t sample = int32_t(float(wav[n]) * gain);
    if (sample > 32767) sample = 32767;
    if (sample < -32768) sample = -32768;
    demodulator.PushSample(int16_t(2048 + (sample >> 4)));

    if ((n % kCodecBlock) != kCodecBlock - 1) {
      continue;
    }
    // Main loop of the bootloader.
    if (demodulator.state() == DEMODULATOR_STATE_OVERFLOW) {
      failure = "demodulator overflow";
      break;
    }
    demodulator.ProcessAtLeast(32);
    while (demodulator.available() && !done && !failure && !skip) {
      const uint8_t symbol = demodulator.NextSymbol();
      const PacketDecoderState state = decoder.ProcessSymbol(symbol);
      switch (state) {
        case PACKET_DECODER_STATE_OK:
          {
            memcpy(&rx[(packet_index % packets_per_block) * kPacketSize],
                   decoder.packet_data(), kPacketSize);
            ++packet_index;
            if ((packet_index % packets_per_block) == 0) {
              // Erase (at the start of a sector) and program: deaf meanwhile.
              const bool erase = (current_address % kSectorSize) == 0;
              flash.insert(flash.end(), rx.begin(), rx.end());
              current_address += kBlockSize;
              skip = size_t((erase ? erase_stall : write_stall) * kSampleRate);
              if (!skip) {
                decoder.Reset();
                demodulator.SyncCarrier(false);
              }
            } else {
              decoder.Reset();
              demodulator.SyncDecision();
            }
          }
          break;
        case PACKET_DECODER_STATE_ERROR_SYNC:
          failure = "sync error";
          break;
        case PACKET_DECODER_STATE_ERROR_CRC:
          failure = "CRC error";
          break;
        case PACKET_DECODER_STATE_END_OF_TRANSMISSION:
          done = true;
          break;
        default:
          break;
      }
    }
  }

  const bool complete = flash.size() == image.size();
  const bool match = complete && memcmp(flash.data(), image.data(), image.size()) == 0;
  int mismatches = 0;
  for (size_t i = 0; i < std::min(flash.size(), image.size()); ++i) {
    if (flash[i] != image[i]) ++mismatches;
  }
  printf("gain %.2f erase_stall %.2fs write_stall %.2fs: %s, %zu/%zu bytes, "
         "end of transmission %s at %.1fs, mismatches=%d%s\n",
         gain, erase_stall, write_stall,
         failure ? failure : "no error",
         flash.size(), image.size(),
         done ? "seen" : "NOT seen",
         double(position) / kSampleRate,
         mismatches,
         match && done && !failure ? " OK" : " FAIL");
  return match && done && !failure ? 0 : 1;
}
