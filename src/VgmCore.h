#pragma once
#include <stdint.h>
#include "Ring.h"
#include "Sn76489.h"
#include "config.h"
#include "ym2612.hpp"  // GENS YM2612 core

struct VgmHeader {
  uint32_t dataOffset;
  uint32_t loopOffset;
  uint32_t ymClock;
  uint32_t psgClock;
};

/*
 * YM2612 core integration uses GENS YM2612 emulator:
 * https://github.com/h1romas4/m5stack-synth-emulation
 *
 * Original GENS YM2612 authors:
 * Stéphane Dallongeville (1999-2002)
 * Stéphane Akhoun (2003-2004)
 * David Korth (2008-2009)
 *
 * GENS YM2612 is licensed under GNU GPL v2 or later.
 * Preserve the upstream copyright and license notices in ym2612.hpp/.cpp.
 */

class VgmCore {
public:
  explicit VgmCore(Ring& ring);

  void start(const VgmHeader& h, uint8_t loopRepeats);
  void render(int16_t& l, int16_t& r);

  uint32_t sampleRate() const { return sr_; }
  bool finished() const { return finished_; }
  uint64_t ymUs = 0;

private:

  void parse();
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

  static constexpr uint32_t YmBufSize = 512;
  int ymL_[YmBufSize] = {};
  int ymR_[YmBufSize] = {};
  int* ymOut_[2] = { ymL_, ymR_ };
  uint32_t ymBufPos_ = 0;
  uint32_t ymBufCount_ = 0;

  uint32_t ymInitClock_ = 0;
};
