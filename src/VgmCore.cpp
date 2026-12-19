/*
 * FILE: VgmCore.cpp
 * PURPOSE: VGM command execution, chip-state updates, synthesis and mixing.
 *
 * Parses the VGM stream from Ring, schedules waits in VGM sample time, sends
 * register writes to the GENS YM2612 emulator and the local SN76489 emulator,
 * handles PCM data blocks/stream commands, and mixes chip output into stereo
 * samples for the I2S pipeline.
 *
 * Rendering is block-based and lazy: FM/PSG output is flushed only up to the
 * sample position where a command changes chip state. This avoids rendering
 * unchanged chip state sample-by-sample. The YM DAC stream is captured and
 * mixed separately because its value may change every sample.
 *
 * Keep command operand lengths and buffering assumptions aligned with parse(),
 * Ring availability, and the VGM command specification. cfg::Batch is checked
 * against the YM2612 emulator's scratch-buffer limit at compile time.
 */
#include "VgmCore.h"
#include <stdlib.h>
#if ESP32_SYNTH
#include "esp_timer.h"
#endif
#include <Arduino.h>

// SN76489 attenuation table, 2 dB per step; 15 = off.
// Defined here (not in the header) to stay compatible with the default toolchain flags.
const int16_t Sn76489::Vol[16] = {
    2048, 1626, 1292, 1026, 815, 647, 514, 408,
    324, 257, 205, 162, 129, 102, 81, 0
};

namespace {
constexpr uint32_t VgmRate = 44100;
// Longest command plus operands. parse() only runs a command when this many bytes are
// buffered (or the stream ended), so exec() never pops half a command.
constexpr uint32_t MinBytes = 16;

static_assert(cfg::Batch <= MAX_UPDATE_LENGTH, "Batch exceeds YM2612 scratch buffers");
}  // namespace

VgmCore::VgmCore(Ring& ring) : ring_(ring) {}

void VgmCore::allocPcm() {
  pcmCap_ = cfg::PcmBankMax;
  while (!(pcm_ = (uint8_t*)malloc(pcmCap_)) && pcmCap_ > 8192) pcmCap_ -= 8192;
  if (!pcm_) pcmCap_ = 0;
}

void VgmCore::start(const VgmHeader& h, uint8_t loopRepeats) {
  Serial.printf("[CORE] start data=0x%lx loop=0x%lx ym=%lu psg=%lu repeats=%u\n",
                (unsigned long)h.dataOffset, (unsigned long)h.loopOffset,
                (unsigned long)h.ymClock, (unsigned long)h.psgClock, loopRepeats);
  hdr_ = h;
  hasYm_ = h.ymClock != 0;
  hasPsg_ = h.psgClock != 0;
  loopsLeft_ = loopRepeats;
  finished_ = false;
  outWait_ = 0;
  acc_ = 0;
  pcmSize_ = 0;
  pcmPos_ = 0;
  pcmBlockCount_ = 0;
  pcmStreamPlaying_ = false;
  pcmStreamLoop_ = false;
  pcmStreamReverse_ = false;
  blkDst_ = nullptr;
  blkRemain_ = 0;
  pos_ = 0;
  fmLen_ = 0;
  psgLen_ = 0;
  sr_ = VgmRate;
  if (hasYm_) {
    // YM2612_Init rebuilds large tables; only redo it when the clock changes.
    if (ymInitClock_ != h.ymClock) {
      if (YM2612_Init(static_cast<int>(h.ymClock), static_cast<int>(sr_), 0)) hasYm_ = false;
      else ymInitClock_ = h.ymClock;
    }
    if (hasYm_) YM2612_Reset();
  }
  psg_.start(hasPsg_ ? h.psgClock : 3579545, sr_);
  if (!pcm_) allocPcm();  // after YM tables claim heap
#if ESP32_SYNTH
  Serial.printf("heap free=%u largest=%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
#elif PICO_SYNTH
  Serial.println("heap metrics: ESP-IDF heap API unavailable on RP2040");
#endif
}


// Render FM for [fmLen_, upTo). Timers advance over the same span.
void VgmCore::flushFm(uint32_t upTo) {
  if (!hasYm_ || upTo <= fmLen_) return;
  int len = static_cast<int>(upTo - fmLen_);
  int* b[2] = {fmL_ + fmLen_, fmR_ + fmLen_};
#if ESP32_SYNTH
  int64_t startUs = esp_timer_get_time();
#else
  uint32_t startUs = micros();
#endif
  YM2612_ClearBuffer(b, len);
  YM2612_Update(b, len);
  YM2612_Timers_Update(len);
#if ESP32_SYNTH
  ymUs += esp_timer_get_time() - startUs;
#else
  ymUs += static_cast<uint32_t>(micros() - startUs); // wrap-safe for short render blocks
#endif
  fmLen_ = upTo;
}

void VgmCore::flushPsg(uint32_t upTo) {
  if (!hasPsg_) return;
  for (; psgLen_ < upTo; psgLen_++)
    psgBuf_[psgLen_] = static_cast<int16_t>((psg_.sample() * cfg::PsgGainQ8) >> 8);
}

// Pass 1: run commands, flushing FM/PSG only when a write needs the chip state up to
// pos_, and record the DAC level per sample. Pass 2: mix everything to 16-bit stereo.
void VgmCore::renderBlock(int16_t* out, uint32_t n) {
  if (n > cfg::Batch) n = cfg::Batch;
  fmLen_ = 0;
  psgLen_ = 0;
  for (uint32_t i = 0; i < n;) {
    pos_ = i;
    parse();
    // Active PCM streams can update the YM DAC at any output sample, so don't
    // let the normal wait batching skip over stream ticks.
    uint32_t run = pcmStreamPlaying_ ? 1 :
        (outWait_ ? (outWait_ < n - i ? outWait_ : n - i) : 1);
    tickPcmStream();
    int dl = 0, dr = 0;
    if (hasYm_) YM2612_GetDac(&dl, &dr);
    for (uint32_t k = 0; k < run; k++) {
      dacL_[i + k] = static_cast<int16_t>(dl);
      dacR_[i + k] = static_cast<int16_t>(dr);
    }
    if (outWait_) outWait_ -= run;
    i += run;
  }
  pos_ = n;
  flushFm(n);
  flushPsg(n);

  for (uint32_t i = 0; i < n; i++) {
    int32_t L = 0, R = 0;
    if (hasYm_) {
      L = ((fmL_[i] + dacL_[i]) * cfg::YmGainQ8) >> 8;
      R = ((fmR_[i] + dacR_[i]) * cfg::YmGainQ8) >> 8;
    }
    if (hasPsg_) {
      L += psgBuf_[i];
      R += psgBuf_[i];
    }
    out[i * 2] = L > 32767 ? 32767 : (L < -32768 ? -32768 : L);
    out[i * 2 + 1] = R > 32767 ? 32767 : (R < -32768 ? -32768 : R);
  }
}

// Run commands until a wait is queued or the stream runs dry.
// During a loop handoff the stream keeps flowing from Ring's cache, so no stall here.
void VgmCore::parse() {
  while (outWait_ == 0 && !finished_) {
    if (blkRemain_) {
      if (!drainBlock()) return;
      continue;
    }
    uint32_t n = ring_.avail();
    if (n < MinBytes && !ring_.ended()) return;
    if (n == 0) {
      Serial.printf("[CORE][EOF] ring empty ended=%u blockRemain=%lu wait=%lu\n",
                    ring_.ended() ? 1U : 0U, (unsigned long)blkRemain_,
                    (unsigned long)outWait_);
      finished_ = true;
      return;
    }
    exec(ring_.pop());
  }
}

// VGM commands
void VgmCore::exec(uint8_t c) {
  switch (c) {
    case 0x50: // PSG write
      flushPsg(pos_);
      psg_.write(ring_.pop());
      return;
    case 0x52: // YM2612 port 0 write
    case 0x53: { // YM2612 port 1 write
      uint8_t a = ring_.pop();
      uint8_t d = ring_.pop();
      if (!hasYm_) return;
      if (c == 0x52) {
        if (a != 0x2A) flushFm(pos_);  // DAC data write needs no FM sync
        YM2612_Write(0, a);
        YM2612_Write(1, d);
      } else {
        flushFm(pos_);
        YM2612_Write(2, a);
        YM2612_Write(3, d);
      }
      return;
    }
    case 0x61: { // wait n samples
      uint32_t n = ring_.pop();
      n |= (uint32_t)ring_.pop() << 8;
      addWait(n);
      return;
    }
    case 0x62: // wait 735 samples (60th of a second)
      addWait(735);
      return;
    case 0x63: // wait 882 samples (50th of a second)
      addWait(882);
      return;
    case 0x66: // end of sound data
      onEnd();
      return;
    case 0x67: // data block
      beginBlock();
      return;
    case 0xE0: // set PCM bank size
      pcmPos_ = pop4();
      return;
    case 0x90: { // Setup PCM stream: id, chip, port, register/command
      uint8_t id = ring_.pop();
      uint8_t chip = ring_.pop();
      uint8_t port = ring_.pop();
      uint8_t command = ring_.pop();
      if (id == 0 && chip == 0x02 && port == 0 && command == 0x2A) {
        pcmStreamConfigured_ = true;
        pcmStreamChip_ = chip;
        pcmStreamPort_ = port;
        pcmStreamCommand_ = command;
      }
      return;
    }
    case 0x91: { // Set stream data bank and sample stepping
      uint8_t id = ring_.pop();
      uint8_t bank = ring_.pop();
      uint8_t step = ring_.pop();
      uint8_t base = ring_.pop();
      if (id == 0) {
        pcmStreamBank_ = bank;
        pcmStreamStep_ = step ? step : 1;
        pcmStreamBase_ = base;
      }
      return;
    }
    case 0x92: { // Set stream frequency
      uint8_t id = ring_.pop();
      uint32_t freq = pop4();
      if (id == 0) pcmStreamFreq_ = freq;
      return;
    }
    case 0x93: { // Start stream at a PCM bank offset
      uint8_t id = ring_.pop();
      uint32_t offset = pop4();
      uint8_t mode = ring_.pop();
      uint32_t length = pop4();
      if (id != 0 || !pcmStreamConfigured_ || pcmStreamBank_ != 0 ||
          !pcmStreamFreq_ || !pcm_) return;
      uint8_t lenMode = mode & 0x0F;  // 1=steps 2=ms 3=to end
      if (offset != 0xFFFFFFFF) pcmPos_ = offset;  // -1 keeps position
      if (pcmPos_ >= pcmSize_ || lenMode == 0 || lenMode > 3) return;
      uint64_t span;
      if (lenMode == 1) span = (uint64_t)length * pcmStreamStep_;
      else if (lenMode == 2) span = (uint64_t)length * pcmStreamFreq_ / 1000 * pcmStreamStep_;
      else span = pcmSize_ - pcmPos_;
      uint32_t avail = pcmSize_ - pcmPos_;
      pcmStreamStart_ = pcmPos_;
      pcmStreamEnd_ = pcmPos_ + (span < avail ? (uint32_t)span : avail);
      pcmStreamLoop_ = (mode & 0x80) != 0;
      pcmStreamReverse_ = (mode & 0x10) != 0;
      if (pcmStreamReverse_) pcmPos_ = pcmStreamEnd_ - 1;
      pcmStreamRateAcc_ = 0;
      pcmStreamPlaying_ = pcmStreamEnd_ > pcmStreamStart_;
      return;
    }
    case 0x94: { // Stop stream
      uint8_t id = ring_.pop();
      if (id == 0) pcmStreamPlaying_ = false;
      return;
    }
    case 0x95: { // Fast start: stream id, block id, flags
      uint8_t id = ring_.pop();
      uint16_t blockId = ring_.pop();
      blockId |= static_cast<uint16_t>(ring_.pop()) << 8;
      uint8_t flags = ring_.pop();
      if (id == 0 && pcmStreamConfigured_ && pcmStreamFreq_ &&
          blockId < pcmBlockCount_ && pcmBlockLength_[blockId]) {
        // 0x95 selects an individual recorded-data block in the bank,
        // not the whole concatenated bank. Furnace files commonly have
        // several sample blocks and switch among them during playback.
        uint32_t blockStart = pcmBlockStart_[blockId];
        uint32_t blockLength = pcmBlockLength_[blockId];
        uint32_t blockEnd = blockStart + blockLength;
        pcmStreamStart_ = blockStart + pcmStreamBase_;
        pcmStreamEnd_ = blockEnd;
        pcmStreamRateAcc_ = 0;
        pcmStreamLoop_ = (flags & 0x01) != 0;
        pcmStreamReverse_ = (flags & 0x10) != 0;
        pcmPos_ = pcmStreamReverse_ ? (pcmStreamEnd_ - 1) : pcmStreamStart_;
        pcmStreamPlaying_ = pcmPos_ >= blockStart && pcmPos_ < pcmStreamEnd_;
      }
      return;
    }
  }

  if ((c & 0xF0) == 0x70) {
    addWait((c & 0x0F) + 1);
    return;
  }
  if ((c & 0xF0) == 0x80) {  // 0x8n: DAC sample from PCM bank, then wait n
    uint8_t d = pcmPos_ < pcmSize_ ? pcm_[pcmPos_++] : 0x80;
    if (hasYm_) {
      YM2612_Write(0, 0x2A);
      YM2612_Write(1, d);
    }
    addWait(c & 0x0F);
    return;
  }
  skip(operandLen(c));
}

uint8_t VgmCore::popStreamByte() {
  if (!pcmStreamPlaying_ || pcmPos_ >= pcmStreamEnd_ || pcmPos_ >= pcmSize_) {
    pcmStreamPlaying_ = false;
    return 0x80;
  }
  uint8_t value = pcm_[pcmPos_];
  if (pcmStreamReverse_) {
    if (pcmPos_ < pcmStreamStart_ + pcmStreamStep_) {
      if (pcmStreamLoop_) pcmPos_ = pcmStreamEnd_ - 1;
      else pcmStreamPlaying_ = false;
    } else {
      pcmPos_ -= pcmStreamStep_;
    }
  } else {
    pcmPos_ += pcmStreamStep_;
    if (pcmPos_ >= pcmStreamEnd_) {
      if (pcmStreamLoop_) pcmPos_ = pcmStreamStart_;
      else pcmStreamPlaying_ = false;
    }
  }
  return value;
}

void VgmCore::tickPcmStream() {
  if (!pcmStreamPlaying_ || !hasYm_ || !pcmStreamFreq_) return;
  pcmStreamRateAcc_ += pcmStreamFreq_;
  while (pcmStreamRateAcc_ >= sr_ && pcmStreamPlaying_) {
    pcmStreamRateAcc_ -= sr_;
    YM2612_Write(0, 0x2A);
    YM2612_Write(1, popStreamByte());
  }
}

void VgmCore::addWait(uint32_t n) {
  uint32_t t = acc_ + n * sr_;
  outWait_ += t / VgmRate;
  acc_ = t % VgmRate;
}

void VgmCore::beginBlock() {
  ring_.pop();
  uint8_t type = ring_.pop();
  uint32_t size = pop4() & 0x7FFFFFFF;
  blkRemain_ = size;
  blkType_ = type;
  blkBlockStart_ = pcmSize_;
  blkDst_ = (type == 0x00 && pcm_) ? pcm_ + pcmSize_ : nullptr;
}

bool VgmCore::drainBlock() {
  while (blkRemain_) {
    if (!ring_.avail()) {
      if (ring_.ended()) {
        blkRemain_ = 0;
        finished_ = true;
      }
      return false;
    }
    uint8_t b = ring_.pop();
    if (blkDst_ && blkDst_ < pcm_ + pcmCap_) *blkDst_++ = b;
    blkRemain_--;
  }
  if (blkDst_) {
    pcmSize_ = blkDst_ - pcm_;
    uint32_t storedLength = pcmSize_ - blkBlockStart_;
    if (storedLength && pcmBlockCount_ < PcmBlockSlots) {
      pcmBlockStart_[pcmBlockCount_] = blkBlockStart_;
      pcmBlockLength_[pcmBlockCount_] = storedLength;
      pcmBlockCount_++;
    }
  }
  blkDst_ = nullptr;
  return true;
}

// End command: loop back via Ring (cache first, file refill in background) or finish.
void VgmCore::onEnd() {
  Serial.printf("[CORE] command 0x66 end; loop=0x%lx repeatsLeft=%u\n",
                (unsigned long)hdr_.loopOffset, loopsLeft_);
  if (hdr_.loopOffset && loopsLeft_) {
    loopsLeft_--;
    ring_.loop(hdr_.loopOffset);
  } else {
    Serial.println("[CORE] playback finished by 0x66");
    finished_ = true;
  }
}

// Skip n bytes from the ring. The caller must ensure enough bytes are available.
void VgmCore::skip(uint32_t n) {
  while (n--) ring_.pop();
}

// Pop a 32-bit little-endian value from the ring. The caller must ensure enough bytes are available.
uint32_t VgmCore::pop4() {
  uint32_t v = ring_.pop();
  v |= (uint32_t)ring_.pop() << 8;
  v |= (uint32_t)ring_.pop() << 16;
  v |= (uint32_t)ring_.pop() << 24;
  return v;
}

// Return the number of bytes of operands for a command, or 0 if unknown.
uint32_t VgmCore::operandLen(uint8_t c) {
  if (c >= 0x30 && c <= 0x3F) return 1;
  if (c >= 0x40 && c <= 0x4E) return 2;
  if (c == 0x4F) return 1;
  if (c >= 0x51 && c <= 0x5F) return 2;
  if (c >= 0xA0 && c <= 0xBF) return 2;
  if (c >= 0xC0 && c <= 0xDF) return 3;
  if (c >= 0xE1) return 4;
  switch (c) {
    case 0x64:
      return 3;
    case 0x68:
      return 11;
    case 0x90:
    case 0x91:
    case 0x95:
      return 4;
    case 0x92:
      return 5;
    case 0x93:
      return 10;
    case 0x94:
      return 1;
  }
  return 0;
}
