#pragma once
#include <stdint.h>

class Sn76489 {
public:
  void start(uint32_t clock, uint32_t sampleRate) {
    step_ = (uint32_t)(((uint64_t)(clock / 16) << 16) / sampleRate);
    acc_ = 0;
    last_ = 0;
    latch_ = 0;
    lfsr_ = 0x8000;
    for (int i = 0; i < 4; i++) {
      reg_[i * 2] = 1;
      reg_[i * 2 + 1] = 0x0F;
      cnt_[i] = 0;
      pos_[i] = 1;
    }
    reg_[6] = 0;
  }

  void write(uint8_t v) {
    if (v & 0x80) {
      latch_ = (v >> 4) & 7;
      reg_[latch_] = (reg_[latch_] & 0x3F0) | (v & 0x0F);
    } else if (!(latch_ & 1) && latch_ < 5) {
      reg_[latch_] = (reg_[latch_] & 0x00F) | ((v & 0x3F) << 4);
    } else {
      reg_[latch_] = v & 0x0F;
    }
    if (latch_ == 6) lfsr_ = 0x8000;
  }

  int32_t sample() {
    acc_ += step_;
    uint32_t n = acc_ >> 16;
    acc_ &= 0xFFFF;
    if (!n) return last_;
    int32_t sum = 0;
    for (uint32_t k = 0; k < n; k++) {
      tick();
      sum += mix();
    }
    last_ = sum / (int32_t)n;
    return last_;
  }

private:
  static constexpr int16_t Vol[16] = {2048, 1626, 1292, 1026, 815, 647, 514, 408,
                                      324,  257,  205,  162,  129, 102, 81,  0};
  static constexpr uint16_t StuckBelow = 6;

  void tick() {
    for (int i = 0; i < 3; i++) {
      if (--cnt_[i] <= 0) {
        cnt_[i] = reg_[i * 2] ? reg_[i * 2] : 1;
        pos_[i] ^= 1;
      }
    }
    uint8_t nf = reg_[6] & 3;
    int32_t reload = nf == 3 ? reg_[4] : (0x10 << nf);
    if (--cnt_[3] <= 0) {
      cnt_[3] = reload ? reload : 1;
      pos_[3] ^= 1;
      if (pos_[3]) {
        uint16_t fb = (reg_[6] & 4) ? ((lfsr_ ^ (lfsr_ >> 3)) & 1) : (lfsr_ & 1);
        lfsr_ = (lfsr_ >> 1) | (fb << 15);
      }
    }
  }

  int32_t mix() const {
    int32_t s = 0;
    for (int i = 0; i < 3; i++) {
      int32_t v = Vol[reg_[i * 2 + 1]];
      bool hi = reg_[i * 2] < StuckBelow ? true : pos_[i];
      s += hi ? v : -v;
    }
    int32_t n = Vol[reg_[7]];
    s += (lfsr_ & 1) ? n : -n;
    return s;
  }

  uint16_t reg_[8];
  uint8_t latch_;
  int32_t cnt_[4];
  uint8_t pos_[4];
  uint16_t lfsr_;
  uint32_t step_, acc_;
  int32_t last_;
};
