/*
 * FILE: config.h
 * PURPOSE: Central compile-time configuration for the ESP32 VGM player.
 *
 * Defines I2S pin assignments, audio DMA/batch sizes, VGM ring and loop-cache
 * capacities, PCM-bank allocation limit, YM/PSG mix gains, loop repetition
 * count, playlist limits, and a heap diagnostic helper.
 *
 * IMPORTANT: cfg::Batch must not exceed MAX_UPDATE_LENGTH in the YM2612 core.
 * cfg::RingSize must remain a power of two because Ring uses index masking.
 * Adjust memory-related values with ESP32 heap/stack headroom in mind.
 */
#pragma once
#include <stdint.h>
#include <Arduino.h>
#ifndef ESP32_SYNTH
#define ESP32_SYNTH 0
#endif

#ifndef PICO_SYNTH
#define PICO_SYNTH 0
#endif

#if (ESP32_SYNTH + PICO_SYNTH) != 1
#error "Define exactly one of ESP32_SYNTH=1 or PICO_SYNTH=1"
#endif

#if ESP32_SYNTH
#include <esp_heap_caps.h>
#elif PICO_SYNTH
#include <stdlib.h>
#endif

// Platform-neutral allocation API used by the VGM player.
#if ESP32_SYNTH
#define SYNTH_MALLOC(size) heap_caps_malloc((size), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#define SYNTH_FREE(ptr) heap_caps_free(ptr)
#elif PICO_SYNTH
#define SYNTH_MALLOC(size) malloc(size)
#define SYNTH_FREE(ptr) free(ptr)
#endif

#ifndef PIN_I2S_BCK
#define PIN_I2S_BCK 26
#endif
#ifndef PIN_I2S_WS
#define PIN_I2S_WS 25
#endif
#ifndef PIN_I2S_DOUT
#define PIN_I2S_DOUT 27
#endif

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

#ifndef PIN_BTN_PREV
#define PIN_BTN_PREV 16
#endif
#ifndef PIN_BTN_NEXT
#define PIN_BTN_NEXT 17
#endif
#ifndef PIN_BTN_PLAY
#define PIN_BTN_PLAY 18
#endif
#ifndef PIN_BTN_MODE
#define PIN_BTN_MODE 19
#endif
#ifndef PIN_OLED_SDA
#define PIN_OLED_SDA 21
#endif
#ifndef PIN_OLED_SCL
#define PIN_OLED_SCL 22
#endif

namespace cfg {

constexpr int PinBck = PIN_I2S_BCK;
constexpr int PinWs = PIN_I2S_WS;
constexpr int PinDout = PIN_I2S_DOUT;

// I2S DMA queue: 8 x 256 frames = ~46 ms of audio at 44.1 kHz.
constexpr int DmaBuffers = 8;
constexpr int DmaFrames = 256;
// Samples rendered per i2s_write call. Must stay <= MAX_UPDATE_LENGTH (ym2612.hpp);
// YM2612_Update has no bounds check on its LFO scratch buffers.
constexpr uint32_t Batch = 512;

#if PICO_SYNTH
constexpr uint32_t RingSize = 8192;
constexpr uint32_t LoopCacheSize = 4096;
constexpr uint32_t PcmBankMax = 65536;
#else
// VGM byte stream buffer between the file reader and the synth. Power of two (index masking).
constexpr uint32_t RingSize = 16384;
// First bytes at the loop point, kept in RAM. The synth plays from it while the file
// reader seeks and refills the ring, so it must outlast the seek (~60 ms measured).
constexpr uint32_t LoopCacheSize = 8192;
// Upper bound for the YM2612 DAC PCM bank (0x67 data block); reduced in 8 KB steps until malloc succeeds.
constexpr uint32_t PcmBankMax = 139264;
#endif

// Mix gains, Q8 fixed point (256 = 1.0).
constexpr int32_t YmGainQ8 = 230;
constexpr int32_t PsgGainQ8 = 256;
// Extra passes through the loop section before the track ends.
constexpr uint8_t LoopRepeats = 2;

constexpr int PinBtnPrev = PIN_BTN_PREV;
constexpr int PinBtnNext = PIN_BTN_NEXT;
constexpr int PinBtnPlay = PIN_BTN_PLAY;
constexpr int PinBtnMode = PIN_BTN_MODE;
constexpr int PinOledSda = PIN_OLED_SDA;
constexpr int PinOledScl = PIN_OLED_SCL;

constexpr uint32_t OledI2cHz = 800000;
constexpr uint32_t OledFrameMs = 25;

constexpr uint32_t BtnDebounceMs = 50;
constexpr uint32_t BtnLongMs = 1000;
constexpr uint32_t BtnHoldMs = 500;
constexpr uint32_t BtnRepeatMs = 120;
constexpr uint8_t VolStep = 5;
constexpr uint8_t MaxLoops = 9;
constexpr uint32_t SettingsSaveDelayMs = 2000;

constexpr uint16_t MaxTracks = 128;
constexpr uint8_t NameLen = 48;

inline void logHeap(const char* tag) {
#if ESP32_SYNTH
  Serial.printf("[heap] %-12s free=%u largest=%u min=%u\n", tag,
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT));
#elif PICO_SYNTH
  // ESP-IDF heap-capability metrics are not available on RP2040.
  Serial.printf("[heap] %-12s RP2040 heap metrics unavailable\n", tag);
#endif
}

}  // namespace cfg
