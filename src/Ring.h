/*
 * FILE: Ring.h
 * PURPOSE: Lock-light byte queue shared by the VGM file reader and synthesizer.
 *
 * Byte ring between the file reader (loop task, core 1) and the synth (core 0).
 * Single producer / single consumer: the reader owns head, the synth owns tail.
 *
 * Loop handoff: at the end command the synth does not wait for the file. It switches
 * to `cache` (the bytes at the loop point) and keeps rendering, while the reader
 * seeks and refills the ring starting at loopOffset + cacheLen. Once the cache is
 * used up the synth continues from the ring seamlessly.
 */
#pragma once
#include <stdint.h>
#include "config.h"

// GCC compiler/memory barrier used by the single-producer/single-consumer ring.
// Supported by both the ESP32 and RP2040 GCC toolchains.
#ifndef RING_MEMORY_BARRIER
#define RING_MEMORY_BARRIER() __sync_synchronize()
#endif

struct Ring {
  static constexpr uint32_t Mask = cfg::RingSize - 1;

  uint8_t buf[cfg::RingSize];
  volatile uint32_t head = 0;
  volatile uint32_t tail = 0;
  volatile bool eof = false;
  volatile bool seekReq = false;  // synth -> reader: re-seek to seekTo
  volatile bool ringValid = true; // false from loop() until the reader finished refilling
  volatile uint32_t seekTo = 0;

  // Consumer-side state, touched only by the synth.
  const uint8_t* cache = nullptr;
  uint32_t cacheLen = 0;
  uint32_t cachePos = 0;
  bool inCache = false;

  uint32_t used() const { return head - tail; }

  // Bytes the synth may pop: cache remainder, plus the ring once it is valid again.
  uint32_t avail() const {
    if (!inCache) return used();
    return (cacheLen - cachePos) + (ringValid ? used() : 0);
  }

  // eof is stale while the ring is being re-seeked, hence the ringValid check.
  bool ended() const { return eof && ringValid; }

  void setCache(const uint8_t* p, uint32_t n) {
    cache = p;
    cacheLen = n;
  }

  // Called by the synth at the end command. If still inside the cache (loop shorter
  // than the cache) only rewind; the pending refill already targets the right offset.
  void loop(uint32_t off) {
    cachePos = 0;
    if (inCache) return;
    inCache = true;
    ringValid = false;
    seekTo = off;
    RING_MEMORY_BARRIER();
    seekReq = true;
  }

  uint32_t writable() const {
    uint32_t space = cfg::RingSize - used();
    uint32_t toEnd = cfg::RingSize - (head & Mask);
    return space < toEnd ? space : toEnd;
  }

  uint8_t* writePtr() { return buf + (head & Mask); }

  void commit(uint32_t n) {
    RING_MEMORY_BARRIER();
    head = head + n;
  }

  uint8_t pop() {
    if (inCache) {
      if (cachePos < cacheLen) return cache[cachePos++];
      if (!ringValid) return 0;
      inCache = false;
    }
    if (!used()) return 0;
    uint8_t b = buf[tail & Mask];
    RING_MEMORY_BARRIER();
    tail = tail + 1;
    return b;
  }

  void reset() {
    head = 0;
    tail = 0;
    eof = false;
    seekReq = false;
    ringValid = true;
    inCache = false;
    cachePos = 0;
  }
};
