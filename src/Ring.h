#pragma once
#include <stdint.h>
#include "config.h"

struct Ring {
  static constexpr uint32_t Mask = cfg::RingSize - 1;

  uint8_t buf[cfg::RingSize];
  volatile uint32_t head = 0;
  volatile uint32_t tail = 0;
  volatile bool eof = false;
  volatile bool seekReq = false;
  volatile uint32_t seekTo = 0;

  uint32_t used() const { return head - tail; }

  uint32_t writable() const {
    uint32_t space = cfg::RingSize - used();
    uint32_t toEnd = cfg::RingSize - (head & Mask);
    return space < toEnd ? space : toEnd;
  }

  uint8_t* writePtr() { return buf + (head & Mask); }

  void commit(uint32_t n) {
    __sync_synchronize();
    head = head + n;
  }

  uint8_t pop() {
    if (!used()) return 0;
    uint8_t b = buf[tail & Mask];
    __sync_synchronize();
    tail = tail + 1;
    return b;
  }

  void reset() {
    head = 0;
    tail = 0;
    eof = false;
    seekReq = false;
  }
};
