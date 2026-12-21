/*
 * FILE: main.cpp
 * PURPOSE: Firmware entry point and playback orchestration.
 *
 * The Arduino loop/task on core 1 owns LittleFS, playlist scanning, VGM file
 * reads, ring-buffer filling, and loop-point re-seeking. The synth task on
 * core 0 consumes VGM bytes, runs VgmCore, mixes/render audio, and writes I2S.
 *
 * Track flow: Idle -> Ready -> Playing -> Done. A small RAM loop cache lets
 * playback continue while the file-reading side seeks and refills the ring.
 * This file also configures I2S, handles track navigation/state, reports
 * metadata and heap diagnostics, and pulses the onboard LED during file reads.
 *
 * Keep file access on the reader side; do not make the audio task block on
 * LittleFS or serial/UI work. Shared playback state and ring handoff must stay
 * consistent with the single-producer/single-consumer design in Ring.h.
 */
#ifndef ESP32_SYNTH
#define ESP32_SYNTH 0
#endif
#ifndef PICO_SYNTH
#define PICO_SYNTH 0
#endif
#if (ESP32_SYNTH + PICO_SYNTH) != 1
#error "Define exactly one of ESP32_SYNTH or PICO_SYNTH to 1"
#endif

#include <Arduino.h>
#include <LittleFS.h>
#if ESP32_SYNTH
#include <driver/i2s.h>
#elif PICO_SYNTH
#include <I2S.h>
#endif
#include <string.h>

#include "Ring.h"
#include "VgmCore.h"
#include "VgmMetadata.h"
#include "config.h"
#include "AudioTap.h"
#include "Settings.h"
#if ESP32_SYNTH
#include <Preferences.h>
#include "Buttons.h"
#include "OledDisplay.h"
#endif

// Two tasks share the Ring:
//  - loop() on core 1 owns the LittleFS file: scans tracks, reads data into the ring,
//    and services loop re-seeks (pump).
//  - synthTask on core 0 (priority 5) interprets VGM, renders audio and feeds I2S.
// Track lifecycle: Idle -> Ready (header parsed, ring primed) -> Playing -> Done.
namespace {

enum State : uint8_t { Idle, Ready, Playing, Done };

const char* stateName(State s) {
  switch (s) {
    case Idle:    return "Idle";
    case Ready:   return "Ready";
    case Playing: return "Playing";
    case Done:    return "Done";
    default:      return "Unknown";
  }
}

#if PICO_SYNTH
I2S picoI2s(OUTPUT, cfg::PinBck, cfg::PinDout);
#endif

Ring ring;
VgmCore core(ring);

volatile State state = Idle;
volatile bool stopReq = false;
volatile bool paused = false;
bool manualSkip = false;
VgmHeader pendingHdr;
Settings settings;
uint8_t pendingLoops = settings.loops;
volatile uint32_t playedSamples = 0;
int32_t gainNow = 0;

char names[cfg::MaxTracks][cfg::NameLen];
uint16_t trackCount;
uint16_t current;
int8_t dir = 1;
File file;

// Bytes at the loop point, read once per track; lets the synth cross the loop seamlessly.
uint8_t loopCache[cfg::LoopCacheSize];
uint32_t loopCacheLen = 0;

constexpr uint32_t FileReadLedBytes = 1024;
constexpr uint32_t FileReadLedPulseMs = 50;

volatile uint32_t renderUs = 0;
volatile uint32_t renderBlocks = 0;

uint32_t fileReadByteCount = 0;
bool fileReadLedActive = false;
uint32_t fileReadLedOffAt = 0;

void pulseFileReadLed() {
  digitalWrite(LED_BUILTIN, HIGH);
  fileReadLedActive = true;
  fileReadLedOffAt = millis() + FileReadLedPulseMs;
}

void updateFileReadLed() {
  if (fileReadLedActive &&
      (int32_t)(millis() - fileReadLedOffAt) >= 0) {
    digitalWrite(LED_BUILTIN, LOW);
    fileReadLedActive = false;
  }
}

void onFileReadProgress(uint32_t bytesRead) {
  fileReadByteCount += bytesRead;

  while (fileReadByteCount >= FileReadLedBytes) {
    fileReadByteCount -= FileReadLedBytes;
    pulseFileReadLed();
  }
}

bool isVgm(const char* n) {
  size_t len = strlen(n);
  return len > 4 && n[0] != '.' && !strcasecmp(n + len - 4, ".vgm");
}

void scanTracks() {
  File root = LittleFS.open("/", "r");
  for (File f = root.openNextFile(); f && trackCount < cfg::MaxTracks; f = root.openNextFile()) {
    const char* n = f.name();
    if (*n == '/') n++;
    if (!f.isDirectory() && isVgm(n) && strlen(n) < cfg::NameLen) strcpy(names[trackCount++], n);
  }
}

bool readHeader(File& f, VgmHeader& h) {
  uint8_t b[0x40];
  f.seek(0);
  if (f.read(b, sizeof b) != sizeof b || memcmp(b, "Vgm ", 4)) return false;
  auto u32 = [&](uint32_t o) {
    return (uint32_t)b[o] | (uint32_t)b[o + 1] << 8 | (uint32_t)b[o + 2] << 16 | (uint32_t)b[o + 3] << 24;
  };
  uint32_t ver = u32(0x08);
  h.psgClock = u32(0x0C) & 0x3FFFFFFF;
  h.ymClock = ver >= 0x110 ? (u32(0x2C) & 0x3FFFFFFF) : 0;
  uint32_t loop = u32(0x1C);
  h.loopOffset = loop ? 0x1C + loop : 0;
  h.totalSamples = u32(0x18);
  h.loopSamples = u32(0x20);
  uint32_t data = ver >= 0x150 ? u32(0x34) : 0;
  h.dataOffset = data ? 0x34 + data : 0x40;
  return h.ymClock || h.psgClock;
}

bool fill(uint32_t target) {
  bool any = false;
  while (ring.used() < target && !ring.eof) {
    uint32_t n = ring.writable();
    if (n > 512) n = 512;
    if (!n) break;
    size_t got = file.read(ring.writePtr(), n);
    if (!got) ring.eof = true;
    else {
      ring.commit(got);
      any = true;

      onFileReadProgress(got);
    }
  }
  return any;
}

// Reader side of the loop handoff. The synth already plays from loopCache, so the
// seek time (~60 ms) is hidden; the ring restarts right after the cached bytes.
bool pump() {
  if (ring.seekReq) {
    ring.head = 0;
    ring.tail = 0;
    ring.eof = false;
    file.seek(ring.seekTo + loopCacheLen);
    fill(cfg::RingSize);
    __sync_synchronize();
    ring.seekReq = false;
    ring.ringValid = true;
    return true;
  }
  return fill(cfg::RingSize);
}

void advance(bool natural = false) {
  int step = dir;
  if (natural && settings.playMode == PlayOne) step = 0;
  else if (step > 0 && settings.playMode == PlayShuffle && trackCount > 1)
    step = 1 + random(trackCount - 1);
  current = (current + trackCount + step) % trackCount;
  dir = 1;
}

void requestSkip(int8_t d) {
  if (state != Playing && state != Ready) return;
  dir = d;
  manualSkip = true;
  __sync_synchronize();
  stopReq = true;
}

void togglePause() {
  if (state == Playing) paused = !paused;
}

#if ESP32_SYNTH
Button btnPrev(cfg::PinBtnPrev, cfg::BtnHoldMs, cfg::BtnRepeatMs);
Button btnNext(cfg::PinBtnNext, cfg::BtnHoldMs, cfg::BtnRepeatMs);
Button btnPlay(cfg::PinBtnPlay, cfg::BtnLongMs);
Button btnMode(cfg::PinBtnMode, cfg::BtnLongMs);
Preferences prefs;
bool settingsDirty = false;
uint32_t settingsChangedMs = 0;

void loadSettings() {
  prefs.begin("vgm", false);
  const uint8_t vol = prefs.getUChar("vol", settings.volume);
  const uint8_t loops = prefs.getUChar("loops", settings.loops);
  const uint8_t mode = prefs.getUChar("pmode", settings.playMode);
  settings.volume = vol > 100 ? 100 : vol;
  settings.loops = loops > cfg::MaxLoops ? cfg::MaxLoops : loops;
  settings.playMode = mode < PlayModeCount ? (PlayMode)mode : PlayAll;
  settings.channelFlip = prefs.getBool("flip", settings.channelFlip);
  prefs.end();
}

void saveSettings() {
  prefs.begin("vgm", false);
  prefs.putUChar("vol", settings.volume);
  prefs.putUChar("loops", settings.loops);
  prefs.putUChar("pmode", settings.playMode);
  prefs.putBool("flip", settings.channelFlip);
  prefs.end();
}

void adjustSetting(int row, int delta) {
  switch (row) {
    case ROW_VOLUME:
      settings.volume = constrain((int)settings.volume + delta * cfg::VolStep, 0, 100);
      break;
    case ROW_LOOPS:
      settings.loops = constrain((int)settings.loops + delta, 0, cfg::MaxLoops);
      break;
    case ROW_PLAY_MODE:
      settings.playMode = (PlayMode)((settings.playMode + PlayModeCount + delta) % PlayModeCount);
      break;
    case ROW_CHANNEL_FLIP:
      settings.channelFlip = !settings.channelFlip;
      break;
  }
  settingsDirty = true;
  settingsChangedMs = millis();
}

void adjustVolume(int delta) {
  adjustSetting(ROW_VOLUME, delta);
  OledDisplay::instance().showVolume();
}

void handleButtons() {
  OledDisplay& ui = OledDisplay::instance();
  const uint32_t now = millis();
  const ScreenMode screen = ui.screenMode();
  const bool inSettings = screen == SCREEN_SETTINGS;
  const bool inDetail = inSettings && ui.settingsDetailOpen();

  Button::Event prev = btnPrev.poll(now);
  Button::Event next = btnNext.poll(now);
  Button::Event play = btnPlay.poll(now);
  Button::Event mode = btnMode.poll(now);

  if (prev == Button::Short) {
    if (inDetail) adjustSetting(ui.settingsRow(), -1);
    else if (inSettings) ui.settingsMoveRow(-1);
    else if (screen == SCREEN_WAVE) ui.decreaseWaveGain();
    else requestSkip(-1);
  } else if (prev == Button::Long || prev == Button::Repeat) {
    adjustVolume(-1);
  }

  if (next == Button::Short) {
    if (inDetail) adjustSetting(ui.settingsRow(), 1);
    else if (inSettings) ui.settingsMoveRow(1);
    else if (screen == SCREEN_WAVE) ui.increaseWaveGain();
    else requestSkip(1);
  } else if (next == Button::Long || next == Button::Repeat) {
    adjustVolume(1);
  }

  if (play == Button::Short) {
    if (inDetail) ui.closeSettingsDetail();
    else if (inSettings && OledDisplay::rowIsBool(ui.settingsRow())) adjustSetting(ui.settingsRow(), 1);
    else if (inSettings) ui.toggleSettingsDetail();
    else togglePause();
  } else if (play == Button::Long) {
    requestSkip(0);
  }

  if (mode == Button::Short) {
    if (inDetail) ui.closeSettingsDetail();
    else ui.cycleScreen();
  } else if (mode == Button::Long) {
    ui.goHome();
  }
}

void uiBegin() {
  loadSettings();
  AudioTap::instance();
  btnPrev.begin();
  btnNext.begin();
  btnPlay.begin();
  btnMode.begin();
  OledDisplay::instance().init(&settings);
  OledDisplay::instance().playIntro();
}

void uiStatus(const char* text) { OledDisplay::instance().setStatus(text); }

void uiTrackLoaded(const VgmHeader& h, const VgmMetadata* m) {
  char fallback[cfg::NameLen];
  strcpy(fallback, names[current]);
  fallback[strlen(fallback) - 4] = '\0';

  const char* title = fallback;
  const char* game = "";
  const char* artist = "";
  const char* year = "";
  if (m) {
    if (m->title[0]) title = m->title;
    game = m->game;
    artist = m->artist[0] ? m->artist : m->system;
    year = m->date;
  }

  uint64_t samples = h.totalSamples;
  if (h.loopOffset) samples += (uint64_t)h.loopSamples * pendingLoops;

  OledDisplay& ui = OledDisplay::instance();
  ui.setTrackInfo(title, game, artist, year);
  ui.setTrackIndex(current + 1, trackCount);
  ui.setChips(h.ymClock, h.psgClock, h.loopOffset != 0, pendingLoops + 1);
  ui.setDuration((uint32_t)(samples * 1000 / 44100));
  ui.setPosition(0);
}

void uiTick() {
  static uint32_t lastUiMs = 0;
  handleButtons();

  const uint32_t now = millis();
  if (now - lastUiMs >= 100) {
    lastUiMs = now;
    OledDisplay& ui = OledDisplay::instance();
    ui.setPlaying(state == Playing && !paused);
    ui.setPosition((uint32_t)((uint64_t)playedSamples * 1000 / 44100));
  }
  if (settingsDirty && now - settingsChangedMs >= cfg::SettingsSaveDelayMs) {
    settingsDirty = false;
    saveSettings();
  }
}

void tapOutput(const int16_t* lr, uint32_t frames) { AudioTap::instance().pushStereo(lr, frames); }
void tapSilence(uint32_t frames) { AudioTap::instance().pushSilence(frames); }
#else
void uiBegin() {}
void uiStatus(const char*) {}
void uiTrackLoaded(const VgmHeader&, const VgmMetadata*) {}
void uiTick() {}
void tapOutput(const int16_t*, uint32_t) {}
void tapSilence(uint32_t) {}
#endif

void startTrack() {
  Serial.printf("[STATE] %s -> START_TRACK index=%u count=%u\n", stateName(state), current, trackCount);
  if (!trackCount) {
    uiStatus("No VGM files");
    delay(500);
    return;
  }
  char path[cfg::NameLen + 2];
  snprintf(path, sizeof path, "/%s", names[current]);
  file = LittleFS.open(path, "r");
  Serial.printf("[FILE] open=%s ok=%u size=%lu cursor=%lu\n", path, file ? 1U : 0U, file ? (unsigned long)file.size() : 0UL, file ? (unsigned long)file.position() : 0UL);
  VgmHeader h;
  if (!file || !readHeader(file, h)) {
    Serial.printf("skip %s\n", names[current]);
    file.close();
    advance();
    return;
  }
  ring.reset();
  loopCacheLen = 0;
  if (h.loopOffset) {
    file.seek(h.loopOffset);
    loopCacheLen = file.read(loopCache, sizeof loopCache);
    file.seek(h.dataOffset);
  } else {
    file.seek(h.dataOffset);
  }
  ring.setCache(loopCache, loopCacheLen);
  Serial.printf("[VGM] dataOffset=0x%lx loopOffset=0x%lx size=%lu cursor=%lu\n",
                (unsigned long)h.dataOffset, (unsigned long)h.loopOffset,
                (unsigned long)file.size(), (unsigned long)file.position());
  bool primed = fill(8192);
  Serial.printf("[RING] primed=%u used=%lu eof=%u fileCursor=%lu\n",
                primed ? 1U : 0U, (unsigned long)ring.used(), ring.eof ? 1U : 0U,
                (unsigned long)file.position());
  uint32_t cursorBeforeMeta = file.position();
  Serial.printf("[META] start cursor=%lu\n", (unsigned long)cursorBeforeMeta);
  VgmMetadata metadata;
  const bool hasMeta = readVgmMetadata(file, metadata);
  if (hasMeta) printVgmMetadata(names[current], metadata);
  else Serial.printf("  File: %s (no GD3 metadata)\n", names[current]);
  Serial.printf("[META] end cursor=%lu expected=%lu ringUsed=%lu eof=%u\n",
                (unsigned long)file.position(), (unsigned long)cursorBeforeMeta,
                (unsigned long)ring.used(), ring.eof ? 1U : 0U);
  Serial.printf("[%u/%u] ym=%lu psg=%lu\n", current + 1, trackCount,
                (unsigned long)h.ymClock, (unsigned long)h.psgClock);
  pendingHdr = h;
  pendingLoops = settings.loops;
  uiTrackLoaded(h, hasMeta ? &metadata : nullptr);
  paused = false;
  stopReq = false;
  __sync_synchronize();
  Serial.printf("[STATE] -> READY track=%s\n", names[current]);
  state = Ready;
}

void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'n') requestSkip(1);
    if (c == 'p') requestSkip(-1);
    if (c == ' ') togglePause();
  }
}

#if ESP32_SYNTH
void initAudio() {
  i2s_config_t c = {};
  c.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  c.sample_rate = 44100;
  c.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  c.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  c.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  c.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  c.dma_buf_count = cfg::DmaBuffers;
  c.dma_buf_len = cfg::DmaFrames;
  c.tx_desc_auto_clear = true;

  i2s_pin_config_t p = {};
  p.mck_io_num = I2S_PIN_NO_CHANGE;
  p.bck_io_num = cfg::PinBck;
  p.ws_io_num = cfg::PinWs;
  p.data_out_num = cfg::PinDout;
  p.data_in_num = I2S_PIN_NO_CHANGE;

  i2s_driver_install(I2S_NUM_0, &c, 0, nullptr);
  i2s_set_pin(I2S_NUM_0, &p);
}
#elif PICO_SYNTH
void initAudio() {
  picoI2s.setBitsPerSample(16);
  picoI2s.setBuffers(cfg::DmaBuffers, cfg::DmaFrames);
  if (!picoI2s.begin(44100)) {
    Serial.println("Pico I2S init failed");
    while (true) delay(1000);
  }
}
#endif

int32_t volumeGainQ8() {
  const uint32_t v = settings.volume;
  return (v * v * 256 + 5000) / 10000;
}

void applyGain(int16_t* b, uint32_t frames, int32_t g0, int32_t g1, bool flip) {
  if (g0 == 256 && g1 == 256 && !flip) return;
  int32_t acc = g0 * 256;
  const int32_t step = ((g1 - g0) * 256) / (int32_t)frames;
  for (uint32_t i = 0; i < frames; i++, acc += step) {
    const int32_t g = acc >> 8;
    const int32_t l = (b[2 * i] * g) >> 8;
    const int32_t r = (b[2 * i + 1] * g) >> 8;
    b[2 * i] = flip ? r : l;
    b[2 * i + 1] = flip ? l : r;
  }
}

// One synthesis iteration. ESP32 runs this in its pinned FreeRTOS task;
// RP2040 runs it from loop1() on the second core.
void synthStep() {
  static int16_t buf[cfg::Batch * 2];
  static uint32_t tailLeft = 0;

  switch (state) {
    case Ready:
      Serial.printf("[SYNTH] READY start; ringAvail=%lu ended=%u\n",
                    (unsigned long)ring.avail(), ring.ended() ? 1U : 0U);
      core.start(pendingHdr, settings.loops);
#if ESP32_SYNTH
      i2s_set_sample_rates(I2S_NUM_0, core.sampleRate());
#elif PICO_SYNTH
      picoI2s.setFrequency(core.sampleRate());
#endif
      Serial.printf("[STATE] READY -> PLAYING rate=%lu\n", (unsigned long)core.sampleRate());
      playedSamples = 0;
      gainNow = 0;
      state = Playing;
      break;

    case Playing: {
      if (!stopReq) {
        if (paused && gainNow == 0) {
          // tapSilence(cfg::Batch);
          vTaskDelay(pdMS_TO_TICKS(10));
          break;
        }
        uint32_t t0 = micros();
        core.renderBlock(buf, cfg::Batch);
        renderUs += micros() - t0;
        renderBlocks++;
        playedSamples += cfg::Batch;
        tapOutput(buf, cfg::Batch);
        const int32_t target = paused ? 0 : volumeGainQ8();
        applyGain(buf, cfg::Batch, gainNow, target, settings.channelFlip);
        gainNow = target;
#if ESP32_SYNTH
        size_t written = 0;
        i2s_write(I2S_NUM_0, buf, sizeof buf, &written, portMAX_DELAY);
#elif PICO_SYNTH
        // Arduino-Pico I2S accepts signed 16-bit words in L/R interleaved order.
        for (uint32_t i = 0; i < cfg::Batch * 2; ++i)
          picoI2s.write(buf[i]);
#endif
      }
      if (core.finished())
        tailLeft = tailLeft > cfg::Batch ? tailLeft - cfg::Batch : 0;

      if (stopReq || (core.finished() && !tailLeft)) {
        Serial.printf("[SYNTH] exit stopReq=%u finished=%u tail=%lu\n",
                      stopReq ? 1U : 0U, core.finished() ? 1U : 0U, (unsigned long)tailLeft);
        stopReq = false;
        Serial.println("[STATE] PLAYING -> DONE");
        state = Done;
      }
      break;
    }

    default:
#if ESP32_SYNTH
      vTaskDelay(pdMS_TO_TICKS(5));
#elif PICO_SYNTH
      delay(1);
#endif
      break;
  }
}

#if ESP32_SYNTH
void synthTask(void*) {
  for (;;) {
    synthStep();
    if (state == Playing) vTaskDelay(1);
  }
}
#endif
}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  uiBegin();
#if ESP32_SYNTH
  if (!LittleFS.begin(false)) {
#elif PICO_SYNTH
  if (!LittleFS.begin()) {
#endif
    Serial.println("LittleFS mount failed; run uploadfs");
    uiStatus("FS mount failed");
    return;
  }
  scanTracks();
  Serial.printf("%u tracks\n", trackCount);
  initAudio();
#if ESP32_SYNTH
  xTaskCreatePinnedToCore(synthTask, "synth", 8192, nullptr, 5, nullptr, 0);
#endif
  while (OledDisplay::instance().isAnimating()) delay(10);
}

void loop() {
  static uint32_t lastStatus = 0;
  if (state == Playing && millis() - lastStatus >= 2000) {
    lastStatus = millis();
    Serial.printf("[PLAYBACK] state=%s ringUsed=%lu avail=%lu eof=%u seekReq=%u fileCursor=%lu size=%lu\n",
                  stateName(state), (unsigned long)ring.used(), (unsigned long)ring.avail(),
                  ring.eof ? 1U : 0U, ring.seekReq ? 1U : 0U,
                  (unsigned long)file.position(), (unsigned long)file.size());
    uint32_t us = renderUs, blocks = renderBlocks;
    renderUs = 0;
    renderBlocks = 0;
    if (blocks) {
      uint64_t budgetUs = (uint64_t)blocks * cfg::Batch * 1000000ULL / 44100;
      uint32_t permille = (uint32_t)((uint64_t)us * 1000 / budgetUs);
      Serial.printf("[LOAD] render=%u.%u%% of realtime (blocks=%lu)\n",
                    permille / 10, permille % 10, (unsigned long)blocks);
    }
  }

  updateFileReadLed();
  uiTick();

  switch (state) {
    case Idle:
      startTrack();
      break;
    case Ready:
    case Playing:
      pollSerial();
      if (!pump()) delay(2);
      break;
    case Done:
      Serial.printf("[STATE] DONE -> CLOSE %s\n", names[current]);
      file.close();
      advance(!manualSkip);
      manualSkip = false;
      Serial.printf("[STATE] -> IDLE nextIndex=%u\n", current);
      state = Idle;
      break;
  }
}


#if PICO_SYNTH
// RP2040 second core: keep synthesis and I2S writes away from filesystem work.
void setup1() {
  while (state == Idle) delay(1);
}

void loop1() {
  synthStep();
}
#endif
