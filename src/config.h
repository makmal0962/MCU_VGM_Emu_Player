#pragma once
#include <stdint.h>
#include <Arduino.h>
#include <esp_heap_caps.h>

#ifndef PIN_I2S_BCK
#define PIN_I2S_BCK 27
#endif
#ifndef PIN_I2S_WS
#define PIN_I2S_WS 25
#endif
#ifndef PIN_I2S_DOUT
#define PIN_I2S_DOUT 4
#endif

namespace cfg {

constexpr int PinBck = PIN_I2S_BCK;
constexpr int PinWs = PIN_I2S_WS;
constexpr int PinDout = PIN_I2S_DOUT;

constexpr int DmaBuffers = 8;
constexpr int DmaFrames = 256;
constexpr uint32_t Batch = 512; // number of samples to render per i2s_write call

constexpr uint32_t RingSize = 16384;
constexpr uint32_t LoopCacheSize = 8192; // loop-head audio/data runway while LittleFS seeks
constexpr uint32_t PcmBankMax = 131072;

constexpr int32_t YmGainQ8 = 230;
constexpr int32_t PsgGainQ8 = 256;
constexpr uint8_t LoopRepeats = 2;

constexpr uint16_t MaxTracks = 128;
constexpr uint8_t NameLen = 48;

inline void logHeap(const char* tag) {
  Serial.printf("[heap] %-12s free=%u largest=%u min=%u\n", tag,
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT));
}

}  // namespace cfg
