/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Edge. All rights reserved.                            *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_KERNEL_WIRELESS_MICROPHONE_CODEC_H_
#define XENIA_KERNEL_WIRELESS_MICROPHONE_CODEC_H_

#include <array>
#include <cstddef>
#include <cstdint>

namespace xe {
namespace kernel {

// Encodes speech the way the Xbox 360 Wireless Microphone sends it. A packet is
// two 128 sample MDCT blocks sharing one envelope of 23 bands, whose
// coefficients are quantized with the bits the envelope allocates to each band.
//
// The tables are the title's own, found in the decoder linked into it.
class WirelessMicrophoneEncoder {
 public:
  static constexpr uint32_t kSampleRate = 32000;
  static constexpr uint32_t kPacketSamples = 256;
  static constexpr uint32_t kPacketSize = 60;

  // False if there's no decoder in the |size| bytes of guest memory at |image|.
  bool LoadTables(const uint8_t* image, size_t size);
  bool has_tables() const { return has_tables_; }

  void Reset() { history_.fill(0.0f); }
  void Encode(const int16_t* samples, uint8_t* packet);

 private:
  static constexpr uint32_t kBlocks = 2;
  static constexpr uint32_t kBlockSamples = 128;
  static constexpr uint32_t kBands = 23;
  static constexpr uint32_t kBlockBits = 193;
  static constexpr uint32_t kMaxBits = 6;

  struct Gain {
    // Of a quantized coefficient.
    float scale;
    float log_scale;
    // What the bit allocation goes by.
    int32_t level;
  };

  void AllocateBits(const std::array<int32_t, kBands>& levels,
                    std::array<int32_t, kBands>& bits) const;

  bool has_tables_ = false;
  std::array<int32_t, kBands> widths_ = {};
  std::array<int32_t, kBands + 1> bounds_ = {};
  std::array<int32_t, kMaxBits + 1> codebook_offsets_ = {};
  std::array<int32_t, 127> codebook_ = {};
  std::array<Gain, 64> first_gains_ = {};
  std::array<std::array<Gain, 2>, 256> gain_pairs_ = {};

  // The windowed transform, by coefficient.
  std::array<std::array<float, kBlockSamples * 2>, kBlockSamples> transform_ =
      {};
  std::array<float, kBlockSamples> history_ = {};
};

}  // namespace kernel
}  // namespace xe

#endif  // XENIA_KERNEL_WIRELESS_MICROPHONE_CODEC_H_
