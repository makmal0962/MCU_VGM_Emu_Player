#pragma once
#include <stdint.h>
#include "Ring.h"
#include "Sn76489.h"
#include "config.h"
#include "ym2612.hpp"

struct VgmHeader {
  uint32_t dataOffset;
  uint32_t loopOffset;
  uint32_t ymClock;
  uint32_t psgClock;
};

class VgmCore {
public:
  explicit VgmCore(Ring& ring);

  void start(const VgmHeader& h, uint8_t loopRepeats);
  void renderBlock(int16_t* out, uint32_t n);

  uint32_t sampleRate() const { return sr_; }
  bool finished() const { return finished_; }
  uint64_t ymUs = 0;

private:

  void parse();
  void flushFm(uint32_t upTo);
  void flushPsg(uint32_t upTo);
  void exec(uint8_t cmd);
  void addWait(uint32_t vgmSamples);
  void beginBlock();
  bool drainBlock();
  void onEnd();
  void skip(uint32_t n);
  uint32_t pop4();
  static uint32_t operandLen(uint8_t cmd);

  Ring& ring_;

  Sn76489 psg_;
  VgmHeader hdr_{};
  bool hasYm_ = false;
  bool hasPsg_ = false;
  bool finished_ = false;
  uint8_t loopsLeft_ = 0;
  uint32_t sr_ = 44100;
  uint32_t outWait_ = 0;
  uint32_t acc_ = 0;

  void allocPcm();
  uint8_t* pcm_ = nullptr;
  uint32_t pcmCap_ = 0;
  uint32_t pcmSize_ = 0;
  uint32_t pcmPos_ = 0;
  uint8_t* blkDst_ = nullptr;
  uint32_t blkRemain_ = 0;

  uint32_t pos_ = 0;
  uint32_t fmLen_ = 0;
  uint32_t psgLen_ = 0;
  int fmL_[cfg::Batch];
  int fmR_[cfg::Batch];
  int16_t dacL_[cfg::Batch];
  int16_t dacR_[cfg::Batch];
  int16_t psgBuf_[cfg::Batch];

  uint32_t ymInitClock_ = 0;
};
