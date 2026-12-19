#pragma once

#include <Arduino.h>
#include <FS.h>

struct VgmMetadata {
  char title[96] = {};
  char game[96] = {};
  char system[64] = {};
  char artist[96] = {};
  char date[24] = {};
  char creator[64] = {};
  char notes[160] = {};
  uint32_t totalSamples = 0;
  uint32_t loopSamples = 0;
  float durationSeconds = 0.0f;
};

// Read the GD3 tag from a VGM file. Returns false if the file has no valid GD3 tag.
bool readVgmMetadata(File& file, VgmMetadata& metadata);

// Print populated metadata fields to the Serial console.
void printVgmMetadata(const char* filename, const VgmMetadata& metadata);
