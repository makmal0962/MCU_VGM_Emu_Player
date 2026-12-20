/*
 * FILE: Buttons.h
 * PURPOSE: Active-low button with release-time short press, one-shot long press and hold repeat.
 */
#pragma once
#include <Arduino.h>
#include "config.h"

class Button {
 public:
  enum Event : uint8_t { None, Short, Long, Repeat };

  Button(uint8_t pin, uint32_t longMs, uint32_t repeatMs = 0)
      : pin_(pin), longMs_(longMs), repeatMs_(repeatMs) {}

  void begin() const { pinMode(pin_, INPUT_PULLUP); }

  Event poll(uint32_t now) {
    const bool down = !digitalRead(pin_);
    if (down && !held_) {
      held_ = true;
      longFired_ = false;
      pressMs_ = now;
    } else if (down) {
      if (!longFired_ && now - pressMs_ >= longMs_) {
        longFired_ = true;
        lastRepeatMs_ = now;
        return Long;
      }
      if (longFired_ && repeatMs_ && now - lastRepeatMs_ >= repeatMs_) {
        lastRepeatMs_ = now;
        return Repeat;
      }
    } else if (held_) {
      held_ = false;
      if (!longFired_ && now - pressMs_ >= cfg::BtnDebounceMs) return Short;
    }
    return None;
  }

 private:
  uint8_t pin_;
  uint32_t longMs_;
  uint32_t repeatMs_;
  uint32_t pressMs_ = 0;
  uint32_t lastRepeatMs_ = 0;
  bool held_ = false;
  bool longFired_ = false;
};
