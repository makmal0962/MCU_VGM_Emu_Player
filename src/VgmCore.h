/*
 * FILE: VgmCore.h
 * PURPOSE: Public interface and internal state for the VGM playback engine.
 *
 * VgmHeader carries the file's playback offsets and chip clocks. VgmCore
 * initializes the sound emulators, interprets VGM commands, renders blocks
 * of stereo PCM, and exposes playback status/sample-rate information.
 *
 * The engine reads bytes through a shared Ring and uses deferred FM/PSG
 * rendering around register-write timestamps. Implementation details such as
 * command parsing, PCM streaming, loop/end handling, and mixing live in
 * VgmCore.cpp.
 *
 * This header also includes the emulator and ring interfaces required by the
 * implementation; keep public declarations and private state in sync with the
 * corresponding .cpp file.
 */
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
  uint32_t totalSamples;
  uint32_t loopSamples;
};

// VGM command interpreter and mixer for YM2612 (GENS core) + SN76489.
//
// Rendering is lazy. renderBlock() walks the command stream for one block of samples
// and renders FM/PSG only up to the sample where a register write lands (flushFm /
// flushPsg), so quiet stretches become one large render call instead of per-sample work.
// The YM2612 DAC (0x2A, 0x8n) changes every sample but does not touch FM state, so it is
// captured per sample into dacL_/dacR_ and mixed afterwards instead of forcing a flush.
class VgmCore {
public:
  explicit VgmCore(Ring& ring);

  void start(const VgmHeader& h, uint8_t loopRepeats);
  void renderBlock(int16_t* out, uint32_t n);

  uint32_t sampleRate() const { return sr_; }
  bool finished() const { return finished_; }
  uint64_t ymUs = 0;  // accumulated YM render time, for profiling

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
  uint8_t popStreamByte();
  void tickPcmStream();
  static uint32_t operandLen(uint8_t cmd);

  Ring& ring_;

  Sn76489 psg_;
  VgmHeader hdr_{};
  bool hasYm_ = false;
  bool hasPsg_ = false;
  bool finished_ = false;
  uint8_t loopsLeft_ = 0;
  uint32_t sr_ = 44100;
  uint32_t outWait_ = 0;  // output samples left before the next command is due
  uint32_t acc_ = 0;      // wait-conversion remainder; always 0 while sr_ == 44100

  void allocPcm();
  uint8_t* pcm_ = nullptr;
  uint32_t pcmCap_ = 0;
  uint32_t pcmSize_ = 0;
  uint32_t pcmPos_ = 0;

  // VGM DAC stream commands (single YM2612 DAC stream for now).
  bool pcmStreamConfigured_ = false;
  bool pcmStreamPlaying_ = false;
  uint8_t pcmStreamChip_ = 0x02; // YM2612
  uint8_t pcmStreamPort_ = 0;
  uint8_t pcmStreamCommand_ = 0x2A; // DAC data
  uint8_t pcmStreamBank_ = 0;
  uint8_t pcmStreamStep_ = 1;
  uint8_t pcmStreamBase_ = 0;
  uint32_t pcmStreamFreq_ = 0;
  uint32_t pcmStreamRateAcc_ = 0;
  uint32_t pcmStreamEnd_ = 0;
  uint32_t pcmStreamStart_ = 0;
  bool pcmStreamReverse_ = false;
  bool pcmStreamLoop_ = false;
  static constexpr uint8_t PcmBlockSlots = 32;
  uint32_t pcmBlockStart_[PcmBlockSlots]{};
  uint32_t pcmBlockLength_[PcmBlockSlots]{};
  uint8_t pcmBlockCount_ = 0;
  uint32_t blkBlockStart_ = 0;
  uint8_t blkType_ = 0xFF;
  uint8_t* blkDst_ = nullptr;
  uint32_t blkRemain_ = 0;

  // Per-block state: pos_ is the sample index commands currently apply to;
  // fmLen_/psgLen_ are how many samples of the block are already rendered.
  uint32_t pos_ = 0;
  uint32_t fmLen_ = 0;
  uint32_t psgLen_ = 0;
  int fmL_[cfg::Batch];
  int fmR_[cfg::Batch];
  int16_t dacL_[cfg::Batch];
  int16_t dacR_[cfg::Batch];
  int16_t psgBuf_[cfg::Batch];

  uint32_t ymInitClock_ = 0;  // clock the YM tables were built for; skips re-init per track
};
