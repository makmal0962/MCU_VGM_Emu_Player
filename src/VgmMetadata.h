/*
 * FILE: VgmMetadata.h
 * PURPOSE: Metadata structure and GD3 reader declarations.
 *
 * VgmMetadata stores the common GD3 fields in fixed-size, zero-initialized
 * character arrays suitable for embedded use. readVgmMetadata() extracts a
 * valid GD3 tag from an open VGM File; printVgmMetadata() writes populated
 * values to Serial.
 *
 * Field capacities are deliberate memory limits. If enlarged, account for
 * the additional RAM used by playlist/playback code.
 */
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
};

// Read the GD3 tag from a VGM file. Returns false if the file has no valid GD3 tag.
bool readVgmMetadata(File& file, VgmMetadata& metadata);

// Print populated metadata fields to the Serial console.
void printVgmMetadata(const char* filename, const VgmMetadata& metadata);
