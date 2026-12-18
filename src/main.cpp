#include <Arduino.h>
#include <LittleFS.h>
#include <driver/i2s.h>
#include <string.h>

#include "Ring.h"
#include "VgmCore.h"
#include "config.h"

namespace {

enum State : uint8_t { Idle, Ready, Playing, Done };

constexpr i2s_port_t Port = I2S_NUM_0;

Ring ring;
VgmCore core(ring);

volatile State state = Idle;
volatile bool stopReq = false;
VgmHeader pendingHdr;

char names[cfg::MaxTracks][cfg::NameLen];
uint16_t trackCount;
uint16_t current;
int8_t dir = 1;
File file;
uint8_t loopCache[cfg::LoopCacheSize];
uint32_t loopCacheLen = 0;

bool isVgm(const char* n) {
  size_t len = strlen(n);
  return len > 4 && n[0] != '.' && !strcasecmp(n + len - 4, ".vgm");
}

void scanTracks() {
  File root = LittleFS.open("/");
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
    }
  }
  return any;
}

bool pump() {
  if (ring.seekReq) {
    digitalWrite(2, 1);
    // int64_t t0 = esp_timer_get_time();
    ring.head = 0;
    ring.tail = 0;
    ring.eof = false;

    // Feed cached loop-head bytes first so the synth can keep rendering
    // while LittleFS performs the slower seek and refills the ring.
    if (loopCacheLen) {
      memcpy(ring.writePtr(), loopCache, loopCacheLen);
      ring.commit(loopCacheLen);
    }
    file.seek(ring.seekTo + loopCacheLen);
    fill(cfg::RingSize);
    __sync_synchronize();
    ring.seekReq = false;
    // int64_t t1 = esp_timer_get_time();
    // Serial.printf("[perf] Seek time=%u\n", (unsigned)(t1 - t0));
    digitalWrite(2, 0);
    return true;
  }
  return fill(cfg::RingSize);
}

void advance() {
  current = (current + trackCount + dir) % trackCount;
  dir = 1;
}

void startTrack() {
  if (!trackCount) {
    delay(500);
    return;
  }
  char path[cfg::NameLen + 2];
  snprintf(path, sizeof path, "/%s", names[current]);
  file = LittleFS.open(path, "r");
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
  fill(8192);
  Serial.printf("[%u/%u] %s  ym=%lu psg=%lu\n", current + 1, trackCount, names[current],
                (unsigned long)h.ymClock, (unsigned long)h.psgClock);
  pendingHdr = h;
  stopReq = false;
  __sync_synchronize();
  state = Ready;
}

void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'n') stopReq = true;
    if (c == 'p') {
      dir = -1;
      stopReq = true;
    }
  }
}

void initI2s() {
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

  i2s_driver_install(Port, &c, 0, nullptr);
  i2s_set_pin(Port, &p);
}

void synthTask(void*) {
  static int16_t buf[cfg::Batch * 2];
  uint32_t tailLeft = 0;
  for (;;) {
    switch (state) {
      case Ready:
        core.start(pendingHdr, cfg::LoopRepeats);
        i2s_set_sample_rates(Port, core.sampleRate());
        tailLeft = core.sampleRate() / 2;
        state = Playing;
        break;
        case Playing: {
          // static int64_t renderUs = 0, writeUs = 0, maxUs = 0;
          // static uint32_t n = 0;
          // int64_t t0 = esp_timer_get_time();
          core.renderBlock(buf, cfg::Batch);
          // int64_t t1 = esp_timer_get_time();
          size_t written;
          i2s_write(Port, buf, sizeof buf, &written, portMAX_DELAY);
          // int64_t t2 = esp_timer_get_time();
          // renderUs += t1 - t0;
          // writeUs += t2 - t1;
          // if (t1 - t0 > maxUs) maxUs = t1 - t0;
          // if (++n >= 100) {
          //   Serial.printf("[perf] render avg=%u max=%u ym=%u write-wait=%u budget=%u us\n",
          //                 (unsigned)(renderUs / n), (unsigned)maxUs, (unsigned)(core.ymUs / n),
          //                 (unsigned)(writeUs / n), (unsigned)(cfg::Batch * 1000000ULL / core.sampleRate()));
          //   renderUs = writeUs = maxUs = 0;
          //   core.ymUs = 0;
          //   n = 0;
          // }
          if (core.finished())
            tailLeft = tailLeft > cfg::Batch ? tailLeft - cfg::Batch : 0;
          if (stopReq || (core.finished() && !tailLeft)) {
            stopReq = false;
            state = Done;
          }
          // Give IDLE0 an opportunity to run periodically.
          // This prevents continuous synthesis from starving the watchdog.
          static uint8_t batches = 0;
          if (++batches >= 4) {
            batches = 0;
            vTaskDelay(1);
          }
            break;
      }
      default:
        vTaskDelay(pdMS_TO_TICKS(5));
        break;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(2, OUTPUT);
  if (!LittleFS.begin(false)) {
    Serial.println("LittleFS mount failed; run uploadfs");
    return;
  }
  scanTracks();
  Serial.printf("%u tracks\n", trackCount);
  initI2s();
  xTaskCreatePinnedToCore(synthTask, "synth", 8192, nullptr, 5, nullptr, 0);
}

void loop() {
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
      file.close();
      advance();
      state = Idle;
      break;
  }
}
