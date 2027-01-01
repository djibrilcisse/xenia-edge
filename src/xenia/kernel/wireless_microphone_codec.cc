/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Edge. All rights reserved.                            *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/kernel/wireless_microphone_codec.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <limits>

namespace xe {
namespace kernel {

namespace {

// Where the decoder's tables are from the first of them.
constexpr size_t kWidthsOffset = 0x000;
constexpr size_t kBoundsOffset = 0x030;
constexpr size_t kCodebookOffsetsOffset = 0x060;
constexpr size_t kCodebookOffset = 0x070;
constexpr size_t kFirstLevelsOffset = 0x170;
constexpr size_t kFirstScalesOffset = 0x270;
constexpr size_t kLevelPairsOffset = 0x3B8;
constexpr size_t kScalePairsOffset = 0x7B8;
constexpr size_t kTablesSize = 0xFB8;

// The RMS of a quantized band before its scale.
constexpr float kUnitLevel = 8192.0f;
constexpr float kPi = 3.14159265358979323846f;

int32_t ReadS16(const uint8_t* p) { return int16_t((p[0] << 8) | p[1]); }
int32_t ReadS32(const uint8_t* p) {
  return int32_t((uint32_t(p[0]) << 24) | (p[1] << 16) | (p[2] << 8) | p[3]);
}

// The decoder's fixed point products, which have to match to the bit.
int32_t ScaleFixed(int32_t value, int32_t factor) {
  return ((value & 0xFFFF) * (factor / 2) >> 15) + (value >> 16) * factor;
}

}  // namespace

bool WirelessMicrophoneEncoder::LoadTables(const uint8_t* image, size_t size) {
  // The bounds, which unlike the widths are distinctive.
  static constexpr uint8_t kSignature[] = {
      0, 0,  0, 2,  0, 4,  0, 6,  0, 8,  0, 10, 0, 12,  0, 14,
      0, 16, 0, 18, 0, 21, 0, 24, 0, 28, 0, 32, 0, 37,  0, 43,
      0, 49, 0, 56, 0, 64, 0, 73, 0, 83, 0, 95, 0, 109, 0, 124};
  has_tables_ = false;
  const uint8_t* end = image + size;
  const uint8_t* match = image;
  const uint8_t* tables = nullptr;
  while (true) {
    match =
        std::search(match, end, std::begin(kSignature), std::end(kSignature));
    if (match == end) {
      return false;
    }
    if (size_t(match - image) >= kBoundsOffset &&
        size_t(end - match) >= kTablesSize - kBoundsOffset) {
      tables = match - kBoundsOffset;
      bool valid = true;
      for (uint32_t i = 0; i < kBands; ++i) {
        widths_[i] = ReadS16(tables + kWidthsOffset + i * 2);
        bounds_[i] = ReadS16(tables + kBoundsOffset + i * 2);
        bounds_[i + 1] = ReadS16(tables + kBoundsOffset + (i + 1) * 2);
        valid &= widths_[i] == bounds_[i + 1] - bounds_[i];
      }
      for (uint32_t i = 0; i <= kMaxBits; ++i) {
        codebook_offsets_[i] = ReadS16(tables + kCodebookOffsetsOffset + i * 2);
        valid &= codebook_offsets_[i] == (1 << i) - 1;
      }
      if (valid) {
        break;
      }
    }
    ++match;
  }

  for (size_t i = 0; i < codebook_.size(); ++i) {
    codebook_[i] = ReadS16(tables + kCodebookOffset + i * 2);
  }
  auto make_gain = [](int32_t mantissa, int32_t shift, int32_t level) {
    Gain gain;
    gain.scale = std::ldexp(float(mantissa), -(shift + 3));
    gain.log_scale = std::log2(std::max(gain.scale, 1.0e-6f));
    gain.level = level;
    return gain;
  };
  for (size_t i = 0; i < first_gains_.size(); ++i) {
    first_gains_[i] =
        make_gain(ReadS16(tables + kFirstScalesOffset + i * 2), -1,
                  ReadS32(tables + kFirstLevelsOffset + i * 4));
  }
  for (size_t i = 0; i < gain_pairs_.size() * 2; ++i) {
    const uint8_t* scale = tables + kScalePairsOffset + i * 4;
    gain_pairs_[i / 2][i % 2] =
        make_gain(ReadS16(scale), ReadS16(scale + 2),
                  ReadS16(tables + kLevelPairsOffset + i * 2) * 1024);
  }

  for (uint32_t k = 0; k < kBlockSamples; ++k) {
    for (uint32_t n = 0; n < kBlockSamples * 2; ++n) {
      // The decoder's output is its coefficients over 8192.
      transform_[k][n] = 8192.0f * 2.0f / kBlockSamples *
                         std::sin(kPi / (kBlockSamples * 2) * (n + 0.5f)) *
                         std::cos(kPi / kBlockSamples *
                                  (n + 0.5f + kBlockSamples / 2) * (k + 0.5f));
    }
  }
  Reset();
  has_tables_ = true;
  return true;
}

void WirelessMicrophoneEncoder::AllocateBits(
    const std::array<int32_t, kBands>& levels,
    std::array<int32_t, kBands>& bits) const {
  constexpr int32_t kOne = 1 << 20;
  constexpr int32_t kTarget = int32_t(kBlockBits) * kOne;
  constexpr int32_t kMaxPasses = 20;
  // 1/124, the coefficients in a block.
  constexpr int32_t kPerCoefficient = 0x210;

  std::array<int32_t, kBands> wanted;
  int32_t sum = -kTarget;
  for (uint32_t i = 0; i < kBands; ++i) {
    const int32_t level = ScaleFixed(levels[i], 0x6000);
    wanted[i] = level + kOne / 2;
    sum += level * widths_[i];
  }
  auto count = [&](int32_t threshold) {
    int32_t total = 0;
    for (uint32_t i = 0; i < kBands; ++i) {
      total += (std::clamp(wanted[i] - threshold, 0, int32_t(kMaxBits) * kOne) &
                ~(kOne - 1)) *
               widths_[i];
    }
    return total;
  };

  int32_t threshold = ScaleFixed(sum, kPerCoefficient);
  int32_t used = count(threshold);
  if (used != kTarget) {
    const int32_t step = ScaleFixed(used - kTarget, kPerCoefficient);
    int32_t passes = 1;
    int32_t low_threshold, low_used;
    do {
      low_threshold = threshold;
      low_used = used;
      threshold += step;
      used = count(threshold);
      ++passes;
    } while (((low_used - kTarget) >> 20) * ((used - kTarget) >> 20) > 0 &&
             passes < kMaxPasses);
    if (used != kTarget) {
      int32_t high_threshold = threshold, high_used = used;
      if (used < kTarget) {
        std::swap(high_threshold, low_threshold);
        std::swap(high_used, low_used);
      }
      // "High" uses more than the target and "low" less.
      bool done = false;
      while (!done) {
        threshold = (low_threshold + high_threshold) >> 1;
        used = count(threshold);
        done = ++passes >= kMaxPasses;
        if (used > kTarget) {
          done |= used == high_used;
          high_threshold = threshold;
          high_used = used;
        } else if (used < kTarget) {
          done |= used == low_used;
          low_threshold = threshold;
          low_used = used;
        } else {
          // The decoder doesn't keep an exact match.
          done = true;
        }
      }
      if (std::abs(high_used - kTarget) < std::abs(low_used - kTarget)) {
        threshold = high_threshold;
        used = high_used;
      } else {
        threshold = low_threshold;
        used = low_used;
      }
    }
  }

  for (uint32_t i = 0; i < kBands; ++i) {
    bits[i] = std::clamp((wanted[i] - threshold) >> 20, 0, int32_t(kMaxBits));
  }
  int32_t left = int32_t(kBlockBits) - (used >> 20);
  for (uint32_t i = 0; i < kBands && left > 0; ++i) {
    if (bits[i] < int32_t(kMaxBits)) {
      ++bits[i];
      left -= widths_[i];
    }
  }
}

void WirelessMicrophoneEncoder::Encode(const int16_t* samples,
                                       uint8_t* packet) {
  std::array<std::array<float, kBlockSamples>, kBlocks> coefficients;
  for (uint32_t block = 0; block < kBlocks; ++block) {
    std::array<float, kBlockSamples * 2> input;
    std::copy(history_.begin(), history_.end(), input.begin());
    for (uint32_t i = 0; i < kBlockSamples; ++i) {
      history_[i] = input[kBlockSamples + i] =
          samples[block * kBlockSamples + i];
    }
    for (uint32_t k = 0; k < kBlockSamples; ++k) {
      float sum = 0.0f;
      for (uint32_t n = 0; n < kBlockSamples * 2; ++n) {
        sum += transform_[k][n] * input[n];
      }
      coefficients[block][k] = sum;
    }
  }

  std::memset(packet, 0, kPacketSize);
  uint32_t position = 0;
  auto write = [&](uint32_t value, uint32_t bit_count) {
    for (uint32_t i = 0; i < bit_count; ++i, ++position) {
      packet[position / 8] |= (value >> i & 1) << (position % 8);
    }
  };

  // Scales are searched for in the log domain, as what's heard is their ratio.
  std::array<float, kBands> wanted;
  for (uint32_t band = 0; band < kBands; ++band) {
    float energy = 0.0f;
    for (const auto& block : coefficients) {
      for (int32_t k = bounds_[band]; k < bounds_[band + 1]; ++k) {
        energy += block[k] * block[k];
      }
    }
    wanted[band] = std::log2(
        std::max(std::sqrt(energy / (kBlocks * widths_[band])) / kUnitLevel,
                 first_gains_[0].scale));
  }
  std::array<int32_t, kBands> levels;
  std::array<float, kBands> scales;
  uint32_t best = 0;
  float best_error = std::numeric_limits<float>::max();
  for (uint32_t i = 0; i < first_gains_.size(); ++i) {
    const float error = std::abs(first_gains_[i].log_scale - wanted[0]);
    if (error < best_error) {
      best = i;
      best_error = error;
    }
  }
  write(best, 6);
  levels[0] = first_gains_[best].level;
  scales[0] = first_gains_[best].scale;
  for (uint32_t band = 1; band < kBands; band += 2) {
    best_error = std::numeric_limits<float>::max();
    for (uint32_t i = 0; i < gain_pairs_.size(); ++i) {
      const float error_0 = gain_pairs_[i][0].log_scale - wanted[band];
      const float error_1 = gain_pairs_[i][1].log_scale - wanted[band + 1];
      const float error = error_0 * error_0 + error_1 * error_1;
      if (error < best_error) {
        best = i;
        best_error = error;
      }
    }
    write(best, 8);
    for (uint32_t i = 0; i < 2; ++i) {
      levels[band + i] = gain_pairs_[best][i].level;
      scales[band + i] = gain_pairs_[best][i].scale;
    }
  }

  std::array<int32_t, kBands> bits;
  AllocateBits(levels, bits);
  for (const auto& block : coefficients) {
    int32_t left = kBlockBits;
    for (uint32_t band = 0; band < kBands; ++band) {
      for (int32_t k = bounds_[band]; k < bounds_[band + 1]; ++k) {
        const int32_t bit_count = std::min(bits[band], left);
        if (!bit_count) {
          continue;
        }
        const int32_t* codes = &codebook_[codebook_offsets_[bit_count]];
        const float target = block[k] / std::max(scales[band], 1.0e-6f);
        uint32_t code = 0;
        for (uint32_t i = 1; i < 1u << bit_count; ++i) {
          if (std::abs(codes[i] - target) < std::abs(codes[code] - target)) {
            code = i;
          }
        }
        write(code, bit_count);
        left -= bit_count;
      }
    }
    // The next block starts at a fixed position.
    position += left;
  }
}

}  // namespace kernel
}  // namespace xe
