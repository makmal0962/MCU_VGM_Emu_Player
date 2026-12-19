/*
 * FILE: Sn76489.h
 * PURPOSE: Lightweight SN76489 PSG emulator used by VgmCore.
 *
 * Models three programmable square-wave tone channels and one noise channel,
 * including the chip's latched register-write format, attenuation registers,
 * tone dividers, and noise LFSR. The internal PSG clock is chipClockHz / 16.
 *
 * sample() advances chip ticks using a fixed-point clock accumulator and
 * averages the ticks within an output sample to reduce aliasing. This is a
 * compact software approximation for playback, not a cycle-perfect hardware
 * model. The volume lookup table is defined in VgmCore.cpp.
 */
#pragma once
#include <stdint.h>

// Minimal SN76489: 3 square channels + LFSR noise.
// The chip runs at clock/16; sample() averages every chip tick that falls inside one
// output sample (box filter) to limit aliasing.

class Sn76489 {
public:
    void start(uint32_t chipClockHz, uint32_t outputSampleRateHz) {
        internalClocksPerSampleQ16 =
            (uint32_t)(((uint64_t)(chipClockHz / 16) << 16)
            / outputSampleRateHz);

        clockFractionAccumulator = 0;
        lastOutputSample = 0;
        latchedRegisterIndex = 0;
        noiseShiftRegister = 0x8000;

        for (int channelIndex = 0; channelIndex < 4; channelIndex++) {
            psgRegisters[channelIndex * 2] = 1;
            psgRegisters[channelIndex * 2 + 1] = 0x0F;

            channelClockCounters[channelIndex] = 0;
            channelOutputStates[channelIndex] = 1;
        }

        psgRegisters[6] = 0;
    }

    void write(uint8_t registerData) {
        if (registerData & 0x80) {
            latchedRegisterIndex = (registerData >> 4) & 7;

            psgRegisters[latchedRegisterIndex] =
                (psgRegisters[latchedRegisterIndex] & 0x3F0)
                | (registerData & 0x0F);

        } else if (!(latchedRegisterIndex & 1)
                   && latchedRegisterIndex < 5) {

            psgRegisters[latchedRegisterIndex] =
                (psgRegisters[latchedRegisterIndex] & 0x00F)
                | ((registerData & 0x3F) << 4);

        } else {
            psgRegisters[latchedRegisterIndex] =
                registerData & 0x0F;
        }

        if (latchedRegisterIndex == 6) {
            noiseShiftRegister = 0x8000;
        }
    }

    int32_t sample() {
        clockFractionAccumulator += internalClocksPerSampleQ16;

        uint32_t internalClockTicks =
            clockFractionAccumulator >> 16;

        clockFractionAccumulator &= 0xFFFF;

        if (!internalClockTicks) {
            return lastOutputSample;
        }

        int32_t accumulatedAmplitude = 0;

        for (uint32_t tickIndex = 0;
             tickIndex < internalClockTicks;
             tickIndex++) {

            tick();

            accumulatedAmplitude += mix();
        }

        lastOutputSample =
            accumulatedAmplitude / (int32_t)internalClockTicks;

        return lastOutputSample;
    }

private:
    static const int16_t Vol[16];
    // Tone periods below this are ultrasonic; hold the output high instead of aliasing.
    static constexpr uint16_t StuckBelow = 6;

    void tick() {
        for (int channelIndex = 0;
             channelIndex < 3;
             channelIndex++) {

            if (--channelClockCounters[channelIndex] <= 0) {

                channelClockCounters[channelIndex] =
                    psgRegisters[channelIndex * 2]
                    ? psgRegisters[channelIndex * 2]
                    : 1;

                channelOutputStates[channelIndex] ^= 1;
            }
        }

        uint8_t noiseFrequencyMode = psgRegisters[6] & 3;

        int32_t noiseCounterReloadValue =
            noiseFrequencyMode == 3
            ? psgRegisters[4]
            : (0x10 << noiseFrequencyMode);

        if (--channelClockCounters[3] <= 0) {

            channelClockCounters[3] =
                noiseCounterReloadValue
                ? noiseCounterReloadValue
                : 1;

            channelOutputStates[3] ^= 1;

            if (channelOutputStates[3]) {

                uint16_t noiseFeedbackBit =
                    (psgRegisters[6] & 4)
                    ? ((noiseShiftRegister
                        ^ (noiseShiftRegister >> 3)) & 1)
                    : (noiseShiftRegister & 1);

                noiseShiftRegister =
                    (noiseShiftRegister >> 1)
                    | (noiseFeedbackBit << 15);
            }
        }
    }

    int32_t mix() const {
        int32_t mixedOutputAmplitude = 0;

        for (int channelIndex = 0;
             channelIndex < 3;
             channelIndex++) {

            int32_t channelAmplitude =
                Vol[psgRegisters[channelIndex * 2 + 1]];

            bool toneOutputIsHigh =
                psgRegisters[channelIndex * 2] < StuckBelow
                ? true
                : channelOutputStates[channelIndex];

            mixedOutputAmplitude +=
                toneOutputIsHigh
                ? channelAmplitude
                : -channelAmplitude;
        }

        int32_t noiseAmplitude = Vol[psgRegisters[7]];

        mixedOutputAmplitude +=
            (noiseShiftRegister & 1)
            ? noiseAmplitude
            : -noiseAmplitude;

        return mixedOutputAmplitude;
    }

    uint16_t psgRegisters[8];
    uint8_t latchedRegisterIndex;

    int32_t channelClockCounters[4];
    uint8_t channelOutputStates[4];

    uint16_t noiseShiftRegister;

    uint32_t internalClocksPerSampleQ16;
    uint32_t clockFractionAccumulator;

    int32_t lastOutputSample;
};
