/*
 * FILE: AudioTap.h
 * PURPOSE: Lock-free mono sample tap (synth core -> display) for FFT/waveform views.
 */
#pragma once
#include <stdint.h>

class AudioTap {
 public:
  static constexpr uint32_t Len = 2048;  // power of two

  static AudioTap& instance() {
    static AudioTap t;
    return t;
  }

  void pushStereo(const int16_t* lr, uint32_t frames) {
    uint32_t p = pos_;
    for (uint32_t i = 0; i < frames; i++, p++)
      buf_[p & Mask] = (int16_t)(((int32_t)lr[2 * i] + lr[2 * i + 1]) >> 1);
    pos_ = p;
  }

  void pushSilence(uint32_t frames) {
    uint32_t p = pos_;
    for (uint32_t i = 0; i < frames; i++, p++) buf_[p & Mask] = 0;
    pos_ = p;
  }

  uint32_t pos() const { return pos_; }
  int16_t at(uint32_t idx) const { return buf_[idx & Mask]; }

 private:
  static constexpr uint32_t Mask = Len - 1;
  int16_t buf_[Len] = {};
  volatile uint32_t pos_ = 0;
};
