#include "VgmCore.h"
#include <stdlib.h>
#include "esp_timer.h"
#include <Arduino.h>

namespace {
constexpr uint32_t VgmRate = 44100;
constexpr uint32_t MinBytes = 16;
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
  blkDst_ = nullptr;
  blkRemain_ = 0;
  ymBufPos_ = 0;
  ymBufCount_ = 0;
  sr_ = VgmRate;
  if (hasYm_) {
    if (ymInitClock_ != h.ymClock) {
      if (YM2612_Init(static_cast<int>(h.ymClock), static_cast<int>(sr_), 1)) hasYm_ = false;
      else ymInitClock_ = h.ymClock;
    }
    if (hasYm_) YM2612_Reset();
  }
  psg_.start(hasPsg_ ? h.psgClock : 3579545, sr_);
  if (!pcm_) allocPcm();  // after YM tables claim heap
  Serial.printf("heap free=%u largest=%u\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}


void VgmCore::render(int16_t& l, int16_t& r) {
    parse();

    int32_t L = 0, R = 0;

    if (hasYm_) {
        if (ymBufPos_ >= ymBufCount_) {
            ymBufPos_ = 0;
            ymBufCount_ = outWait_ < YmBufSize ? outWait_ : YmBufSize;

            if (ymBufCount_ > 0) {
                int64_t t = esp_timer_get_time();
                YM2612_ClearBuffer(ymOut_, static_cast<int>(ymBufCount_));
                YM2612_Update(ymOut_, static_cast<int>(ymBufCount_));
                YM2612_DacAndTimers_Update(ymOut_, static_cast<int>(ymBufCount_));
                ymUs += esp_timer_get_time() - t;
            }
        }

        if (ymBufCount_ > 0) {
            L = (ymL_[ymBufPos_] * cfg::YmGainQ8) >> 8;
            R = (ymR_[ymBufPos_] * cfg::YmGainQ8) >> 8;
            ++ymBufPos_;
        }
    }

    if (hasPsg_) {
        int32_t p = (psg_.sample() * cfg::PsgGainQ8) >> 8;
        L += p;
        R += p;
    }

    if (outWait_) --outWait_;

    l = L > 32767 ? 32767 : (L < -32768 ? -32768 : L);
    r = R > 32767 ? 32767 : (R < -32768 ? -32768 : R);
}

void VgmCore::parse() {
  while (outWait_ == 0 && !finished_ && !ring_.seekReq) {
    if (blkRemain_) {
      if (!drainBlock()) return;
      continue;
    }
    uint32_t n = ring_.used();
    if (n < MinBytes && !ring_.eof) return;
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
      psg_.write(ring_.pop());
      return;
    case 0x52:
    case 0x53: {
      uint8_t a = ring_.pop();
      uint8_t d = ring_.pop();
      if (!hasYm_) return;
      if (c == 0x52) {
        YM2612_Write(0, a);
        YM2612_Write(1, d);
      } else {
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
  }

  if ((c & 0xF0) == 0x70) {
    addWait((c & 0x0F) + 1);
    return;
  }
  if ((c & 0xF0) == 0x80) {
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
    if (!ring_.used()) {
      if (ring_.eof) {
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

void VgmCore::onEnd() {
  if (hdr_.loopOffset && loopsLeft_) {
    Serial.printf("looping, %u loops left\n", (unsigned)loopsLeft_);
    loopsLeft_--;
    ring_.seekTo = hdr_.loopOffset;
    __sync_synchronize();
    ring_.seekReq = true;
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
