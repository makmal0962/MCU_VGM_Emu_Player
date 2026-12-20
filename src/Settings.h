#pragma once
#include <stdint.h>
#include "config.h"

enum PlayMode : uint8_t { PlayAll, PlayOne, PlayShuffle, PlayModeCount };

struct Settings {
  uint8_t volume = 100;
  uint8_t loops = cfg::LoopRepeats;
  PlayMode playMode = PlayAll;
  bool channelFlip = false;
};
