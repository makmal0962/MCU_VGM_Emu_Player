/*
 * FILE: OledDisplay.h
 * PURPOSE: SSD1306 128x64 UI (main/meta/FFT/wave/settings) for the VGM player.
 */
#pragma once
#include <Arduino.h>
#include <U8g2lib.h>
#include <arduinoFFT.h>
#include <math.h>
#include <string.h>
#include "AudioTap.h"
#include "Settings.h"
#include "bintobar_generated.h"
#include "config.h"

#ifndef OLED_META_FONT
#define OLED_META_FONT u8g2_font_unifont_t_japanese3
#endif

enum ScreenMode : uint8_t { SCREEN_MAIN, /*SCREEN_META,*/ SCREEN_FFT, SCREEN_WAVE, SCREEN_SETTINGS, SCREEN_COUNT };
enum SettingsRow : uint8_t { ROW_VOLUME, ROW_LOOPS, ROW_PLAY_MODE, ROW_CHANNEL_FLIP, ROW_COUNT };

static constexpr const char* ROW_LABELS[ROW_COUNT] = {"Volume", "Loop Count", "Play Mode", "Channel Flip"};
static constexpr const char* PLAY_MODE_NAMES[PlayModeCount] = {"Repeat All", "Repeat One", "Shuffle"};

class OledDisplay {
 public:
  static OledDisplay& instance() {
    static OledDisplay d;
    return d;
  }

  // Request the startup intro. OLED task renders it asynchronously.
  void playIntro() {
    m_introStart = millis();
    m_introAnimating = true;
  }

  bool isAnimating() const { return m_introAnimating; }

  void init(const Settings* settings) {
    m_settings = settings;
    m_lock = xSemaphoreCreateMutex();
    m_u8g2.setBusClock(cfg::OledI2cHz);
    if (!m_oledStarted) m_u8g2.begin();
    allocFft();
    xTaskCreatePinnedToCore(taskEntry, "oled", 6144, this, 1, nullptr, 1);
  }

  // --- Navigation ---
  ScreenMode screenMode() const { return m_screen; }
  void cycleScreen() {
    m_settingsDetail = false;
    m_screen = (ScreenMode)((m_screen + 1) % SCREEN_COUNT);
  }
  void goHome() {
    m_settingsDetail = false;
    m_screen = SCREEN_MAIN;
  }
  void decreaseWaveGain() { m_waveGain -= 0.5f; if (m_waveGain < 1.0f) m_waveGain = 3.0f; }
  void increaseWaveGain() { m_waveGain += 0.5f; if (m_waveGain > 3.0f) m_waveGain = 1.0f; }
  void showVolume() { m_volumeShowMs = millis(); }

  int settingsRow() const { return m_settingsRow; }
  bool settingsDetailOpen() const { return m_settingsDetail; }
  void settingsMoveRow(int delta) { m_settingsRow = (m_settingsRow + delta + ROW_COUNT) % ROW_COUNT; }
  void toggleSettingsDetail() { m_settingsDetail = !m_settingsDetail; }
  void closeSettingsDetail() { m_settingsDetail = false; }
  static bool rowIsBool(int row) { return row == ROW_CHANNEL_FLIP; }

  // --- Playback state, pushed from main.cpp ---
  void setPlaying(bool playing) { m_playing = playing; }
  void setPosition(uint32_t ms) { m_positionMs = ms; }
  void setDuration(uint32_t ms) { m_durationMs = ms; }

  void setStatus(const char* text) {
    Lock l(m_lock);
    copy(m_status, sizeof m_status, text);
    m_hasTrack = false;
  }

  void setTrackInfo(const char* title, const char* game, const char* artist, const char* year) {
    Lock l(m_lock);
    copy(m_title, sizeof m_title, title);
    copy(m_game, sizeof m_game, game);
    copy(m_artist, sizeof m_artist, artist);
    copy(m_year, sizeof m_year, year);
    m_scrollStart = millis();
    m_hasTrack = true;
  }

  void setTrackIndex(uint16_t index, uint16_t count) {
    Lock l(m_lock);
    m_index = index;
    m_count = count;
  }

  void setChips(uint32_t ymClock, uint32_t psgClock, bool hasLoop, uint8_t plays) {
    Lock l(m_lock);
    m_ymClock = ymClock;
    m_psgClock = psgClock;
    m_hasLoop = hasLoop;
    m_plays = plays;
  }

 private:
  static constexpr int FFT_SAMPLES = 2048;  // must match bintobar_generated.h
  static constexpr int NYQUIST_BINS = FFT_SAMPLES / 2;
  static constexpr int NUM_BARS = 16;
  static constexpr uint32_t SCROLL_PAUSE_MS = 3000;
  static constexpr int SCROLL_GAP = 32;
  static constexpr int SCROLL_SPEED = 20;  // px/sec
  static constexpr float WAVE_ZOOM = 0.5f;
  static constexpr int SLIDE_STEPS = 5;
  static constexpr uint32_t VOLUME_SHOW_MS = 2000;

  struct Lock {
    SemaphoreHandle_t h;
    explicit Lock(SemaphoreHandle_t m) : h(m) { xSemaphoreTake(h, portMAX_DELAY); }
    ~Lock() { xSemaphoreGive(h); }
  };

  OledDisplay() : m_u8g2(U8G2_R0, U8X8_PIN_NONE, cfg::PinOledScl, cfg::PinOledSda) {}

  U8G2_SSD1306_128X64_NONAME_F_HW_I2C m_u8g2;
  bool m_oledStarted = false;
  volatile bool m_introAnimating = false;
  uint32_t m_introStart = 0;
  const Settings* m_settings = nullptr;
  SemaphoreHandle_t m_lock = nullptr;

  volatile ScreenMode m_screen = SCREEN_MAIN;
  ScreenMode m_lastScreen = SCREEN_MAIN;
  uint8_t m_prev[1024];

  char m_status[32] = "Loading . . .";
  char m_title[96] = "";
  char m_game[96] = "";
  char m_artist[96] = "";
  char m_year[24] = "";
  char m_filename[96] = "";
  uint16_t m_index = 0, m_count = 0;
  uint32_t m_ymClock = 0, m_psgClock = 0;
  uint8_t m_plays = 1;
  bool m_hasLoop = false;
  bool m_hasTrack = false;
  uint32_t m_scrollStart = 0;

  volatile bool m_playing = false;
  volatile uint32_t m_positionMs = 0;
  volatile uint32_t m_durationMs = 0;
  volatile uint32_t m_volumeShowMs = 0;

  volatile int m_settingsRow = 0;
  volatile bool m_settingsDetail = false;
  volatile float m_waveGain = 1.0f;

  float* m_re = nullptr;
  float* m_im = nullptr;
  ArduinoFFT<float>* m_fft = nullptr;
  int m_barHeight[NUM_BARS] = {};
  int m_barPeakHold[NUM_BARS] = {};
  uint32_t m_barPeakMs[NUM_BARS] = {};

  static int iclamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

  static void copy(char* dst, size_t n, const char* src) {
    strncpy(dst, src ? src : "", n - 1);
    dst[n - 1] = '\0';
  }

  static void taskEntry(void* arg) { static_cast<OledDisplay*>(arg)->task(); }

  void allocFft() {
    m_re = (float*)malloc(FFT_SAMPLES * sizeof(float));
    m_im = (float*)malloc(FFT_SAMPLES * sizeof(float));
    if (m_re && m_im) {
      m_fft = new ArduinoFFT<float>(m_re, m_im, FFT_SAMPLES, 44100.0f);
    } else {
      free(m_re);
      free(m_im);
      m_re = m_im = nullptr;
    }
  }

  void task() {
    for (;;) {
      const uint32_t frameStart = millis();
      const ScreenMode screen = m_screen;
      // const bool changed = screen != m_lastScreen;
      // if (changed) {
      //   memcpy(m_prev, m_u8g2.getBufferPtr(), sizeof m_prev);
      //   m_lastScreen = screen;
      // }

      m_u8g2.clearBuffer();
      if (m_introAnimating) {
        drawIntroFrame();
      } else switch (screen) {
        case SCREEN_MAIN: drawMain(); break;
        // case SCREEN_META: drawMeta(); break;
        case SCREEN_FFT: drawFft(); break;
        case SCREEN_WAVE: drawWaveform(); break;
        case SCREEN_SETTINGS: drawSettings(); break;
        default: break;
      }
      if (screen != SCREEN_SETTINGS && m_volumeShowMs && millis() - m_volumeShowMs <= VOLUME_SHOW_MS) drawVolume();

      // if (changed) slideTransition();
      m_u8g2.sendBuffer();

      const uint32_t spent = millis() - frameStart;
      vTaskDelay(spent < cfg::OledFrameMs ? pdMS_TO_TICKS(cfg::OledFrameMs - spent) : 1);
    }
  }

  void drawIntroFrame() {
    constexpr uint32_t ASSEMBLE_MS = 700;
    constexpr uint32_t HOLD_MS = 1000;
    constexpr uint32_t EXIT_MS = 300;
    constexpr int SPLIT_Y = 32; // Horizontal cut through the rendered logo
    constexpr int FINAL_BASELINE = 38;

    // Render the logo once into a temporary framebuffer, then animate its pixels.
    m_u8g2.clearBuffer();
    m_u8g2.setFont(u8g2_font_luBIS14_tr);
    m_u8g2.drawUTF8((128 - m_u8g2.getUTF8Width("VGM Player")) / 2, FINAL_BASELINE, "VGM Player");
    m_u8g2.setFont(u8g2_font_originalsans_tr);
    m_u8g2.drawUTF8((128 - m_u8g2.getUTF8Width("by MikaTsuki")) / 2, FINAL_BASELINE + 18, "by MikaTsuki");

    uint8_t logoBuffer[1024];
    memcpy(logoBuffer, m_u8g2.getBufferPtr(), sizeof logoBuffer);
    m_u8g2.clearBuffer();

    const uint32_t elapsed = millis() - m_introStart;

    // Assemble
    if (elapsed < ASSEMBLE_MS) {
      const int offset = 20 - (int)(elapsed * 20 / ASSEMBLE_MS);
      for (int sy = 0; sy < 64; sy++) {
        const int dy = sy < SPLIT_Y ? sy - offset : sy + offset;
        if (dy < 0 || dy >= 64) continue;
        for (int px = 0; px < 128; px++) {
          const uint8_t bits = logoBuffer[(sy >> 3) * 128 + px];
          if (bits & (1u << (sy & 7))) m_u8g2.drawPixel(px, dy);
        }
      }
      return;
    }

    // Hold
    if (elapsed < ASSEMBLE_MS + HOLD_MS) {
      memcpy(m_u8g2.getBufferPtr(), logoBuffer, sizeof logoBuffer);
      return;
    }

    // Exit
    const uint32_t exitElapsed = elapsed - ASSEMBLE_MS - HOLD_MS;
    if (exitElapsed < EXIT_MS) {
      constexpr int SCANLINE_THICKNESS = 2; // horizontal bands thickness
      const int shift = (int)(exitElapsed * 140 / EXIT_MS);
      for (int bandY = 0; bandY < 64; bandY += SCANLINE_THICKNESS) {
        const int dx = ((bandY / SCANLINE_THICKNESS) & 1) ? -shift : shift;
        const int bandEnd = (bandY + SCANLINE_THICKNESS < 64)
                              ? bandY + SCANLINE_THICKNESS : 64;
        for (int sy = bandY; sy < bandEnd; sy++) {
          for (int px = 0; px < 128; px++) {
            const int destX = px + dx;
            if (destX < 0 || destX >= 128) continue;
            const uint8_t bits = logoBuffer[(sy >> 3) * 128 + px];
            if (bits & (1u << (sy & 7))) m_u8g2.drawPixel(destX, sy);
          }
        }
      }
      return;
    }

    // Mark animation complete; the next OLED task frame draws the normal UI.
    m_introAnimating = false;
  }

  void slideTransition() {
    const uint8_t* cur = m_u8g2.getBufferPtr();
    uint8_t row[128];
    for (int s = 1; s < SLIDE_STEPS; s++) {
      const int off = 128 * s / SLIDE_STEPS;
      for (int p = 0; p < 8; p++) {
        memcpy(row, m_prev + p * 128 + off, 128 - off);
        memcpy(row + 128 - off, cur + p * 128, off);
        u8x8_DrawTile(m_u8g2.getU8x8(), 0, p, 16, row);
      }
      vTaskDelay(pdMS_TO_TICKS(20));
    }
  }

  static void formatTime(uint32_t ms, char* buf, bool unknownIfZero = false) {
    if (unknownIfZero && ms == 0) {
      strcpy(buf, "--:--");
      return;
    }
    const uint32_t s = ms / 1000;
    const uint32_t h = s / 3600, m = (s % 3600) / 60, sec = s % 60;
    if (h > 0) snprintf(buf, 10, "%u:%02u:%02u", (unsigned)h, (unsigned)m, (unsigned)sec);
    else snprintf(buf, 10, "%u:%02u", (unsigned)m, (unsigned)sec);
  }

  static void formatClock(const char* chip, uint32_t hz, char* buf, size_t n) {
    snprintf(buf, n, "%s %u.%02uMHz", chip, (unsigned)(hz / 1000000), (unsigned)((hz / 10000) % 100));
  }

  void drawScrollUTF8(const char* text, int y, uint32_t scrollStart, int x = 0, int width = 128) {
    if (!text || width <= 0) return;

    const int tw = m_u8g2.getUTF8Width(text);
    // Keep drawing inside the requested horizontal area (e.g. clear of row icons).
    m_u8g2.setClipWindow(x, 0, x + width - 1, 63);

    if (tw <= width) {
      m_u8g2.drawUTF8(x, y, text);
      m_u8g2.setMaxClipWindow();
      return;
    }

    const uint32_t elapsed = millis() - scrollStart;
    if (elapsed < SCROLL_PAUSE_MS) {
      m_u8g2.drawUTF8(x, y, text);
      m_u8g2.setMaxClipWindow();
      return;
    }

    const uint32_t tScroll = elapsed - SCROLL_PAUSE_MS;
    const int period = tw + SCROLL_GAP;
    const uint32_t scrollDuration = (period * 1000) / SCROLL_SPEED;
    const uint32_t timeInCycle = tScroll % (scrollDuration + SCROLL_PAUSE_MS);

    if (timeInCycle < scrollDuration) {
      const int offset = (int)((timeInCycle * SCROLL_SPEED) / 1000);
      m_u8g2.drawUTF8(x - offset, y, text);
      m_u8g2.drawUTF8(x - offset + period, y, text);
    } else {
      m_u8g2.drawUTF8(x, y, text);
    }

    m_u8g2.setMaxClipWindow();
  }

  void drawMain() {
    Lock l(m_lock);
    m_u8g2.setFont(u8g2_font_tinyunicode_tr);
    m_u8g2.drawUTF8(0, 5, "VGM Player");

    if (!m_hasTrack) {
      m_u8g2.setFont(u8g2_font_originalsans_tr);
      m_u8g2.drawUTF8((128 - m_u8g2.getUTF8Width(m_status)) / 2, 40, m_status);
      return;
    }

    char buf[32];
    snprintf(buf, sizeof buf, "%u/%u", (unsigned)m_index, (unsigned)m_count);
    m_u8g2.drawUTF8(128 - m_u8g2.getUTF8Width(buf), 5, buf);
    uint8_t bufWidth = m_u8g2.getUTF8Width(buf);

    if(m_hasLoop) {
      snprintf(buf, sizeof buf, "Loop x%u | ", (unsigned)m_plays);
      m_u8g2.drawUTF8(128 - bufWidth - m_u8g2.getUTF8Width(buf), 5, buf);
    }

    const char* title = m_title[0] ? m_title : m_filename;
    m_u8g2.setFont(u8g2_font_originalsans_tr);
    drawScrollUTF8(title, 18, m_scrollStart, 12, 116);

    int line = 30;
    m_u8g2.setFont(u8g2_font_open_iconic_all_1x_t);
    m_u8g2.drawGlyph(0, 18, 0xE1);  // name icon
    m_u8g2.drawGlyph(0, line, 0xE5);  // artist icon
    m_u8g2.drawGlyph(0, line + 10, 0x86);  // game icon
    m_u8g2.drawGlyph(0, line + 20, 0x6B);  // date icon

    m_u8g2.setFont(u8g2_font_tinyunicode_tr);
    drawScrollUTF8(m_artist, line - 2, m_scrollStart, 12, 116);
    drawScrollUTF8(m_game, line + 8, m_scrollStart, 12, 116);
    drawScrollUTF8(m_year, line + 18, m_scrollStart, 12, 116);

    // Draw seek bar and time
    const uint32_t dur = m_durationMs;
    uint32_t pos = m_positionMs;
    if (dur > 0 && pos > dur) pos = dur;

    m_u8g2.drawFrame(0, 52, 128, 4);
    if (dur > 0) {
      const int fill = (int)(128ULL * pos / dur);
      if (fill > 0) m_u8g2.drawBox(0, 52, fill, 4);
    }

    char posStr[10], durStr[10];
    formatTime(pos, posStr);
    formatTime(dur, durStr, true);
    m_u8g2.setFont(u8g2_font_5x7_tf);
    m_u8g2.drawStr(0, 63, posStr);
    m_u8g2.drawStr(128 - m_u8g2.getStrWidth(durStr), 63, durStr);

    m_u8g2.setFont(u8g2_font_open_iconic_all_1x_t);
    m_u8g2.drawGlyph(35, 64, 0xD7);                   // prev
    m_u8g2.drawGlyph(50, 64, m_playing ? 0xD2 : 0xD3);  // pause / play
    m_u8g2.drawGlyph(69, 64, 0xD8);                   // next
    m_u8g2.drawGlyph(84, 64, 0xDB);                  // menu
  }

  void drawMeta() {
    Lock l(m_lock);
    // y=14 title | y=30 game | y=46 artist | y=49-56 seekbar | y=63 time
    m_u8g2.setFont(OLED_META_FONT);
    const char* title = m_title[0] ? m_title : "No Information";
    drawScrollUTF8(title, 14, m_scrollStart);
    drawScrollUTF8(m_artist, 30, m_scrollStart);
    drawScrollUTF8(m_game, 46, m_scrollStart);

    const uint32_t dur = m_durationMs;
    uint32_t pos = m_positionMs;
    if (dur > 0 && pos > dur) pos = dur;

    m_u8g2.drawFrame(0, 49, 128, 7);
    if (dur > 0) {
      const int fill = (int)(128ULL * pos / dur);
      if (fill > 0) m_u8g2.drawBox(0, 49, fill, 7);
    }

    char posStr[10], durStr[10];
    formatTime(pos, posStr);
    formatTime(dur, durStr, true);
    m_u8g2.setFont(u8g2_font_5x7_tf);
    m_u8g2.drawStr(0, 63, posStr);
    m_u8g2.drawStr(128 - m_u8g2.getStrWidth(durStr), 63, durStr);

    m_u8g2.setFont(u8g2_font_open_iconic_all_1x_t);
    m_u8g2.drawGlyph(60, 64, m_playing ? 0xD2 : 0xD3); // pause / play
  }

  void drawVolume() {
    const int vol = m_settings->volume;
    m_u8g2.setDrawColor(0);
    m_u8g2.drawBox(0, 46, 128, 18);
    m_u8g2.setDrawColor(1);
    m_u8g2.drawFrame(0, 47, 128, 7);
    m_u8g2.drawBox(0, 47, 128 * vol / 100, 7);
    char buf[16];
    snprintf(buf, sizeof buf, "Volume : %d", vol);
    m_u8g2.setFont(u8g2_font_originalsans_tr);
    m_u8g2.drawStr((128 - m_u8g2.getStrWidth(buf)) / 2, 63, buf);
  }

  void drawFft() {
    m_u8g2.setFont(u8g2_font_tinyunicode_tr);
    m_u8g2.drawStr(0, 5, "FFT");
    if (!m_fft) {
      m_u8g2.drawStr(0, 20, "FFT buffer alloc failed");
      return;
    }

    const AudioTap& tap = AudioTap::instance();
    const uint32_t start = tap.pos() - FFT_SAMPLES;
    for (int i = 0; i < FFT_SAMPLES; i++) {
      m_re[i] = (float)tap.at(start + i);
      m_im[i] = 0.0f;
    }
    m_fft->windowing(FFTWindow::Hamming, FFTDirection::Forward);
    m_fft->compute(FFTDirection::Forward);
    m_fft->complexToMagnitude();

    int barBinCount[NUM_BARS] = {};
    float barMag[NUM_BARS] = {};
    for (int k = 1; k < NYQUIST_BINS; k++) {
      const int b = (int8_t)pgm_read_byte(&binToBar[k - 1]);
      barMag[b] += m_re[k];
      barBinCount[b]++;
    }

    const float DB_FLOOR = -60.0f;
    const float FFT_REF = 32768.0f * FFT_SAMPLES / 4.0f;
    for (int b = 0; b < NUM_BARS; b++) {
      if (barBinCount[b] > 0) {
        barMag[b] /= barBinCount[b];
        barMag[b] = barMag[b] > 0 ? 20.0f * log10f(barMag[b] / FFT_REF) : DB_FLOOR;
        if (barMag[b] < DB_FLOOR) barMag[b] = DB_FLOOR;
      } else {
        barMag[b] = DB_FLOOR;
      }
    }

    const int BAR_AREA = 54;
    const int BAR_WIDTH = 128 / NUM_BARS;
    const int START_X = (128 - NUM_BARS * BAR_WIDTH) / 2;
    const int BAR_DECAY = 2, PEAK_DECAY = 1;
    const uint32_t PEAK_HOLD_MS = 750;
    const uint32_t now = millis();

    for (int b = 0; b < NUM_BARS; b++) {
      const int target = iclamp((int)(((barMag[b] - DB_FLOOR) / -DB_FLOOR) * BAR_AREA), 0, BAR_AREA);

      if (target >= m_barHeight[b]) m_barHeight[b] = target;
      else m_barHeight[b] = iclamp(m_barHeight[b] - BAR_DECAY, 0, BAR_AREA);

      if (target >= m_barPeakHold[b]) { m_barPeakHold[b] = target; m_barPeakMs[b] = now; }
      else if (now - m_barPeakMs[b] > PEAK_HOLD_MS) m_barPeakHold[b] = iclamp(m_barPeakHold[b] - PEAK_DECAY, 0, BAR_AREA);

      const int h = m_barHeight[b], peak = m_barPeakHold[b];
      if (h > 0) m_u8g2.drawBox(START_X + b * BAR_WIDTH, 63 - h, BAR_WIDTH - 1, h);
      if (peak > h) m_u8g2.drawHLine(START_X + b * BAR_WIDTH, 63 - peak, BAR_WIDTH - 1);
    }
  }

  void drawWaveform() {
    const float gain = m_waveGain;
    char label[16];
    if (gain > 1.0f) snprintf(label, sizeof label, "WAVE x%.1f", gain);
    else snprintf(label, sizeof label, "WAVE");
    m_u8g2.setFont(u8g2_font_tinyunicode_tr);
    m_u8g2.drawStr(0, 5, label);

    const AudioTap& tap = AudioTap::instance();
    int step = (int)((AudioTap::Len / 128) * WAVE_ZOOM);
    if (step < 1) step = 1;
    const uint32_t start = tap.pos() - (uint32_t)(128 * step);

    const int TOP = 9, BOTTOM = 63;
    const int MID = (TOP + BOTTOM) / 2, HALF = (BOTTOM - TOP) / 2;
    for (int x = 0; x < 128; x++) {
      const int16_t v = tap.at(start + (uint32_t)(x * step));
      const int y = iclamp(MID - (int)(((v / 32768.0f) * HALF) * gain), TOP, BOTTOM);
      m_u8g2.drawPixel(x, y);
    }
  }

  void rowValue(int row, char* out, size_t n) const {
    switch (row) {
      case ROW_VOLUME: snprintf(out, n, "%u%%", (unsigned)m_settings->volume); break;
      case ROW_LOOPS: snprintf(out, n, "%u", (unsigned)m_settings->loops); break;
      case ROW_PLAY_MODE: snprintf(out, n, "%s", PLAY_MODE_NAMES[m_settings->playMode]); break;
      case ROW_CHANNEL_FLIP: snprintf(out, n, "%s", m_settings->channelFlip ? "ON" : "OFF"); break;
      default: out[0] = '\0'; break;
    }
  }

  void drawSettings() {
    if (m_settingsDetail) drawSettingsDetail();
    else drawSettingsMenu();
  }

  void drawSettingsMenu() {
    m_u8g2.setFont(u8g2_font_tinyunicode_tr);
    m_u8g2.drawUTF8(0, 5, "Settings");
    m_u8g2.drawHLine(0, 8, 128);

    const int rowH = 9, startY = 16;
    for (int r = 0; r < ROW_COUNT; r++) {
      const int y = startY + r * rowH;
      const bool selected = r == m_settingsRow;
      if (selected) {
        m_u8g2.drawBox(0, y - 7, 128, rowH);
        m_u8g2.setDrawColor(0);
      }
      m_u8g2.drawUTF8(2, y, ROW_LABELS[r]);

      char val[16];
      rowValue(r, val, sizeof val);
      m_u8g2.drawUTF8(126 - m_u8g2.getUTF8Width(val), y, val);

      if (selected) m_u8g2.setDrawColor(1);
    }
  }

  void drawSettingsDetail() {
    const int row = m_settingsRow;
    m_u8g2.setFont(u8g2_font_tinyunicode_tr);
    m_u8g2.drawUTF8(0, 5, ROW_LABELS[row]);

    if (row == ROW_PLAY_MODE) {
      const int rowH = 9, startY = 16;
      for (int id = 0; id < PlayModeCount; id++) {
        const int y = startY + id * rowH;
        const bool selected = id == m_settings->playMode;
        if (selected) {
          m_u8g2.drawBox(10, y - 8, 108, rowH);
          m_u8g2.setDrawColor(0);
        }
        m_u8g2.drawUTF8(14, y, PLAY_MODE_NAMES[id]);
        if (selected) m_u8g2.setDrawColor(1);
      }
      return;
    }

    const bool isVolume = row == ROW_VOLUME;
    const int value = isVolume ? m_settings->volume : m_settings->loops;
    const int maxValue = isVolume ? 100 : cfg::MaxLoops;

    char buf[16];
    if (isVolume) snprintf(buf, sizeof buf, "%d %%", value);
    else snprintf(buf, sizeof buf, "%d loop%s", value, value == 1 ? "" : "s");
    m_u8g2.setFont(u8g2_font_originalsans_tr);
    m_u8g2.drawUTF8((128 - m_u8g2.getUTF8Width(buf)) / 2, 34, buf);

    const int barX = 14, barW = 100, barY = 44;
    m_u8g2.drawFrame(barX, barY, barW, 8);
    const int fill = barW * value / maxValue;
    if (fill > 0) m_u8g2.drawBox(barX, barY, fill, 8);
  }
};
