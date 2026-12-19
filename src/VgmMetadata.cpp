#include "VgmMetadata.h"

#include <string.h>

void appendUtf8(char* out, size_t cap, size_t& used, uint32_t cp) {
  if (cp == 0 || used >= cap - 1) return;
  if (cp < 0x80) {
    out[used++] = (char)cp;
  } else if (cp < 0x800 && used + 2 < cap) {
    out[used++] = (char)(0xC0 | (cp >> 6));
    out[used++] = (char)(0x80 | (cp & 0x3F));
  } else if (cp < 0x10000 && used + 3 < cap) {
    out[used++] = (char)(0xE0 | (cp >> 12));
    out[used++] = (char)(0x80 | ((cp >> 6) & 0x3F));
    out[used++] = (char)(0x80 | (cp & 0x3F));
  } else if (used + 4 < cap) {
    out[used++] = (char)(0xF0 | (cp >> 18));
    out[used++] = (char)(0x80 | ((cp >> 12) & 0x3F));
    out[used++] = (char)(0x80 | ((cp >> 6) & 0x3F));
    out[used++] = (char)(0x80 | (cp & 0x3F));
  }
  out[used] = 0;
}

// GD3 strings are UTF-16LE, terminated by a zero code unit.
bool readGd3String(File& f, char* out, size_t cap) {
  if (!cap) return false;
  size_t used = 0;
  out[0] = 0;
  while (f.available() >= 2) {
    uint8_t b[2];
    if (f.read(b, 2) != 2) break;
    uint16_t u = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
    if (!u) return true;
    uint32_t cp = u;
    if (u >= 0xD800 && u <= 0xDBFF && f.available() >= 2) {
      uint8_t next[2];
      if (f.read(next, 2) == 2) {
        uint16_t lo = (uint16_t)next[0] | ((uint16_t)next[1] << 8);
        if (lo >= 0xDC00 && lo <= 0xDFFF)
          cp = 0x10000UL + (((uint32_t)u - 0xD800) << 10) + ((uint32_t)lo - 0xDC00);
        else {
          appendUtf8(out, cap, used, 0xFFFD);
          cp = lo;
        }
      }
    } else if (u >= 0xDC00 && u <= 0xDFFF) {
      cp = 0xFFFD;
    }
    appendUtf8(out, cap, used, cp);
  }
  return false;
}

// Read GD3 metadata from a VGM file. Returns true if metadata was found.
bool readVgmMetadata(File& f, VgmMetadata& m) {
  // GD3 is usually near EOF. Preserve the shared playback feeder's cursor.
  const uint32_t savedPos = f.position();
  bool found = false;
  memset(&m, 0, sizeof(m));

  do {
    uint8_t h[0x18];
    if (!f.seek(0) || f.read(h, sizeof h) != sizeof h || memcmp(h, "Vgm ", 4))
      break;

    // VGM timing fields are stored in 44.1 kHz samples.
    m.totalSamples = (uint32_t)h[0x18] | (uint32_t)h[0x19] << 8 |
                     (uint32_t)h[0x1A] << 16 | (uint32_t)h[0x1B] << 24;
    uint8_t timing[4];
    if (f.seek(0x20) && f.read(timing, sizeof timing) == sizeof timing) {
      m.loopSamples = (uint32_t)timing[0] | (uint32_t)timing[1] << 8 |
                      (uint32_t)timing[2] << 16 | (uint32_t)timing[3] << 24;
    }
    m.durationSeconds = (float)m.totalSamples / 44100.0f;

    // GD3 offset is relative to 0x14, the GD3 offset field itself.
    uint32_t gd3Rel = (uint32_t)h[0x14] | (uint32_t)h[0x15] << 8 |
                      (uint32_t)h[0x16] << 16 | (uint32_t)h[0x17] << 24;
    if (!gd3Rel) break;

    uint32_t gd3Pos = 0x14 + gd3Rel;
    if (!f.seek(gd3Pos)) break;

    uint8_t tag[12];
    if (f.read(tag, sizeof tag) != sizeof tag || memcmp(tag, "Gd3 ", 4))
      break;

    uint32_t tagBytes = (uint32_t)tag[8] | (uint32_t)tag[9] << 8 |
                        (uint32_t)tag[10] << 16 | (uint32_t)tag[11] << 24;
    if (tagBytes < 2 || tagBytes > 65536) break;
    uint32_t tagEnd = gd3Pos + 12 + tagBytes;

    char fields[11][160] = {};
    for (uint8_t i = 0; i < 11 && f.position() < tagEnd; i++)
      readGd3String(f, fields[i], sizeof fields[i]);

    // GD3 stores English/Japanese pairs. Prefer English; use Japanese if empty.
    strncpy(m.title, fields[0][0] ? fields[0] : fields[1], sizeof(m.title) - 1);
    strncpy(m.game, fields[2][0] ? fields[2] : fields[3], sizeof(m.game) - 1);
    strncpy(m.system, fields[4][0] ? fields[4] : fields[5], sizeof(m.system) - 1);
    strncpy(m.artist, fields[6][0] ? fields[6] : fields[7], sizeof(m.artist) - 1);
    strncpy(m.date, fields[8], sizeof(m.date) - 1);
    strncpy(m.creator, fields[9], sizeof(m.creator) - 1);
    strncpy(m.notes, fields[10], sizeof(m.notes) - 1);
    found = true;
  } while (false);

  if (!f.seek(savedPos)) {
    Serial.printf("[META][WARN] cursor restore failed; wanted=%lu now=%lu\n",
                  (unsigned long)savedPos, (unsigned long)f.position());
    return false;
  }
  Serial.printf("[META] found=%u cursor restored=%lu\n",
                found ? 1U : 0U, (unsigned long)f.position());
  return found;
}

// Print the metadata to Serial. Fields may be empty.
void printVgmMetadata(const char* filename, const VgmMetadata& m) {
  Serial.printf("  File: %s\n", filename);
  if (m.title[0]) Serial.printf("  Title: %s\n", m.title);
  if (m.game[0]) Serial.printf("  Game: %s\n", m.game);
  if (m.system[0]) Serial.printf("  System: %s\n", m.system);
  if (m.artist[0]) Serial.printf("  Artist: %s\n", m.artist);
  if (m.date[0]) Serial.printf("  Date: %s\n", m.date);
  if (m.creator[0]) Serial.printf("  VGM creator: %s\n", m.creator);
  if (m.notes[0]) Serial.printf("  Notes: %s\n", m.notes);
  if (m.totalSamples) Serial.printf("  Duration: %.2f s\n", m.durationSeconds);
  if (m.loopSamples) Serial.printf("  Loop: %.2f s\n", (float)m.loopSamples / 44100.0f);
}

