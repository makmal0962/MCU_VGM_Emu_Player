#include "VgmCore.h"
#include <stdlib.h>
#include "esp_timer.h"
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
  while (!(pcm_ = (uint8_t*)malloc(pcmCap_)) && pcmCap_ > 8192) pcmCap_ /= 2;
  if (!pcm_) pcmCap_ = 0;
}

void VgmCore::start(const VgmHeader& h, uint8_t loopRepeats) {
  hdr_ = h;
  hasYm_ = h.ymClock != 0;
  hasPsg_ = h.psgClock != 0;
  loopsLeft_ = loopRepeats;
  finished_ = false;
  outWait_ = 0;
  acc_ = 0;
  pcmSize_ = 0;
  pcmPos_ = 0;
  pcmStreamConfigured_ = false;
  pcmStreamPlaying_ = false;
  pcmStreamFreq_ = 0;
  pcmStreamRateAcc_ = 0;
  pcmStreamWritesLeft_ = 0;
  pcmStreamLoopLength_ = 0;
  pcmStreamReverse_ = false;
  pcmStreamLoop_ = false;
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
  Serial.printf("heap free=%u largest=%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}


// Render FM for [fmLen_, upTo). Timers advance over the same span.
void VgmCore::flushFm(uint32_t upTo) {
  if (!hasYm_ || upTo <= fmLen_) return;
  int len = static_cast<int>(upTo - fmLen_);
  int* b[2] = {fmL_ + fmLen_, fmR_ + fmLen_};
  int64_t t = esp_timer_get_time();
  YM2612_ClearBuffer(b, len);
  YM2612_Update(b, len);
  YM2612_Timers_Update(len);
  ymUs += esp_timer_get_time() - t;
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
      finished_ = true;
      return;
    }
    exec(ring_.pop());
  }
}

void VgmCore::exec(uint8_t c) {
  switch (c) {
    case 0x50:
      flushPsg(pos_);
      psg_.write(ring_.pop());
      return;
    case 0x52:
    case 0x53: {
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
    case 0x61: {
      uint32_t n = ring_.pop();
      n |= (uint32_t)ring_.pop() << 8;
      addWait(n);
      return;
    }
    case 0x62:
      addWait(735);
      return;
    case 0x63:
      addWait(882);
      return;
    case 0x66:
      onEnd();
      return;
    case 0x67:
      beginBlock();
      return;
    case 0xE0:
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
    case 0x93: { // Start/change stream position and playback length
      uint8_t id = ring_.pop();
      uint32_t offset = pop4();
      uint8_t mode = ring_.pop();
      uint32_t length = pop4();
      if (id != 0 || !pcmStreamConfigured_ || pcmStreamBank_ != 0 ||
          !pcmStreamFreq_ || !pcm_ || !pcmSize_) return;

      // FFFFFFFF means retain the current position. Step base is an offset
      // added to the selected start position, per the VGM DAC-stream spec.
      if (offset != 0xFFFFFFFFu) {
        uint64_t p = (uint64_t)offset + pcmStreamBase_;
        pcmStreamStart_ = p < pcmSize_ ? (uint32_t)p : pcmSize_;
        pcmPos_ = pcmStreamStart_;
      } else {
        pcmStreamStart_ = pcmPos_;
      }

      uint8_t lengthMode = mode & 0x0F;
      pcmStreamReverse_ = (mode & 0x10) != 0;
      pcmStreamLoop_ = (mode & 0x80) != 0;
      pcmStreamRateAcc_ = 0;

      // Mode 0 only changes the position; playback state/length is unchanged.
      if (lengthMode == 0) return;

      if (pcmStreamReverse_) {
        if (pcmPos_ >= pcmSize_) pcmPos_ = pcmSize_ ? pcmSize_ - 1 : 0;
        pcmStreamEnd_ = 0;
      } else {
        pcmStreamEnd_ = pcmSize_;
      }

      if (lengthMode == 1) { // number of chip write commands
        pcmStreamWritesLeft_ = length;
      } else if (lengthMode == 2) { // duration in milliseconds
        pcmStreamWritesLeft_ = (uint64_t)pcmStreamFreq_ * length / 1000;
      } else if (lengthMode == 3) { // until end of bank
        if (pcmStreamReverse_)
          pcmStreamWritesLeft_ = pcmPos_ / pcmStreamStep_ + 1;
        else
          pcmStreamWritesLeft_ = (pcmSize_ - pcmPos_ + pcmStreamStep_ - 1) / pcmStreamStep_;
      } else {
        pcmStreamPlaying_ = false;
        return;
      }
      // A stream cannot read past the bank. Clamp explicit lengths to the
      // number of data commands available in the selected direction.
      uint32_t available = pcmStreamReverse_ ? pcmPos_ / pcmStreamStep_ + 1 :
          (pcmSize_ - pcmPos_ + pcmStreamStep_ - 1) / pcmStreamStep_;
      if (pcmStreamWritesLeft_ > available) pcmStreamWritesLeft_ = available;
      pcmStreamLoopLength_ = pcmStreamWritesLeft_;
      pcmStreamPlaying_ = pcmStreamWritesLeft_ != 0 && pcmPos_ < pcmSize_;
      return;
    }
    case 0x94: { // Stop stream
      uint8_t id = ring_.pop();
      if (id == 0) pcmStreamPlaying_ = false;
      return;
    }
    case 0x95: { // Fast start: stream id, block id, flags
      uint8_t id = ring_.pop();
      uint8_t blockId = ring_.pop();
      uint8_t flags = ring_.pop();
      if (id == 0 && pcmStreamConfigured_ && pcmStreamFreq_ &&
          blockId == 0 && pcmSize_) {
        pcmStreamStart_ = pcmStreamBase_ < pcmSize_ ? pcmStreamBase_ : 0;
        pcmPos_ = (flags & 0x10) ? pcmSize_ - 1 : pcmStreamStart_;
        pcmStreamReverse_ = (flags & 0x10) != 0;
        pcmStreamLoop_ = (flags & 0x01) != 0;
        pcmStreamEnd_ = pcmStreamReverse_ ? 0 : pcmSize_;
        pcmStreamWritesLeft_ = pcmStreamReverse_ ? pcmPos_ / pcmStreamStep_ + 1 :
            (pcmSize_ - pcmPos_ + pcmStreamStep_ - 1) / pcmStreamStep_;
        pcmStreamLoopLength_ = pcmStreamWritesLeft_;
        pcmStreamRateAcc_ = 0;
        pcmStreamPlaying_ = pcmStreamWritesLeft_ != 0;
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
  if (!pcmStreamPlaying_ || !pcmSize_ || !pcmStreamWritesLeft_) {
    pcmStreamPlaying_ = false;
    return 0x80;
  }

  uint32_t readPos = pcmPos_;
  if (readPos >= pcmSize_) {
    pcmStreamPlaying_ = false;
    return 0x80;
  }
  uint8_t value = pcm_[readPos];
  if (pcmStreamReverse_) {
    if (pcmPos_ >= pcmStreamStep_) pcmPos_ -= pcmStreamStep_;
    else pcmPos_ = 0;
  } else {
    pcmPos_ += pcmStreamStep_;
  }
  pcmStreamWritesLeft_--;

  if (!pcmStreamWritesLeft_) {
    if (pcmStreamLoop_) {
      pcmPos_ = pcmStreamReverse_ ?
          (pcmStreamStart_ < pcmSize_ ? pcmStreamStart_ : pcmSize_ - 1) :
          (pcmStreamStart_ < pcmSize_ ? pcmStreamStart_ : 0);
      // Keep the configured length for seamless repeat.
      pcmStreamWritesLeft_ = pcmStreamLoopLength_;
      if (!pcmStreamWritesLeft_) pcmStreamPlaying_ = false;
    } else {
      pcmStreamPlaying_ = false;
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
  if (blkDst_) pcmSize_ = blkDst_ - pcm_;
  blkDst_ = nullptr;
  return true;
}

// End command: loop back via Ring (cache first, file refill in background) or finish.
void VgmCore::onEnd() {
  if (hdr_.loopOffset && loopsLeft_) {
    loopsLeft_--;
    ring_.loop(hdr_.loopOffset);
  } else {
    finished_ = true;
  }
}

void VgmCore::skip(uint32_t n) {
  while (n--) ring_.pop();
}

uint32_t VgmCore::pop4() {
  uint32_t v = ring_.pop();
  v |= (uint32_t)ring_.pop() << 8;
  v |= (uint32_t)ring_.pop() << 16;
  v |= (uint32_t)ring_.pop() << 24;
  return v;
}

uint32_t VgmCore::operandLen(uint8_t c) {
  if (c >= 0x30 && c <= 0x3F) return 1;
  if (c >= 0x40 && c <= 0x4E) return 2;
  if (c == 0x4F) return 1;
  if (c >= 0x51 && c <= 0x5F) return 2;
  if (c >= 0xA0 && c <= 0xBF) return 2;
  if (c >= 0xC0 && c <= 0xDF) return 3;
  if (c >= 0xE1) return 4;
  switch (c) {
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
