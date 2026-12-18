# ESP32 VGM Player

A little VGM player running on an ESP32. It reads songs straight from flash, emulates the sound chips in software, and streams the audio out through I2S.

The goal is pretty simple: get classic Mega Drive-style music playing on a small microcontroller, without turning the project into a giant framework.

Currently only Mega Drive music (with YM2612 + SN76489) supported in this project.

## What it does

- Plays `.vgm` files stored in the ESP32's LittleFS flash filesystem.
- Emulates the Yamaha YM2612 FM chip and SN76489 PSG.
- Mixes FM, PSG, and YM2612 DAC audio into 16-bit stereo PCM.
- Outputs audio at 44.1 kHz through I2S.
- Automatically moves to the next track when playback finishes.
- Supports a small serial control interface for skipping tracks.
- Uses a ring buffer to stream VGM data while the synth task keeps rendering.
- Caches a short chunk from the beginning of a VGM loop to help keep playback going while LittleFS seeks back to the loop point.

It's still WIP, so compatibility and playback behavior may depend on the VGM file.

## Hardware

The default `esp32dev` environment uses these I2S pins:

| Signal | GPIO |
| --- | ---: |
| BCLK | 27 |
| LRCLK / WS | 25 |
| DATA OUT | 4 |

Connect the I2S output to a compatible DAC or I2S audio module.

If your board uses different pins, you can override `PIN_I2S_BCK`, `PIN_I2S_WS`, and `PIN_I2S_DOUT` in the build flags.

## Build and upload

You'll need [PlatformIO](https://platformio.org/) with the Espressif32 platform and Arduino framework.

Clone or the project, open it in PlatformIO, then build:

```bash
pio run -e esp32dev
```

Upload the firmware:

```bash
pio run -e esp32dev -t upload
```

The project uses a custom partition table in `partitions.csv` and LittleFS for storing music files. The current layout includes two 1 MiB OTA app slots and a 1.875 MiB filesystem partition, so make sure your ESP32 module has enough flash for that layout.

## Music files

Drop your (uncompressed) `.vgm` files into the project's `data/` folder. The player scans the root of LittleFS at startup and builds a track list from the files it finds.

Upload the filesystem image with:

```bash
pio run -e esp32dev -t uploadfs
```

Then upload the firmware if you haven't already:

```bash
pio run -e esp32dev -t upload
```

The project includes a couple of sample files in `data/` for testing. Keep the files uncompressed and use the `.vgm` extension.

The player currently scans up to 128 tracks, with filenames limited to 47 characters plus the terminating null byte.

## Controls

Open the serial monitor at **115200 baud**.

| Key | Action |
| --- | --- |
| `n` | Skip to the next track |
| `p` | Go to the previous track |

Playback starts automatically after boot. The track list and current track are printed to the serial monitor.

## Source structure

The project is split into a few main parts:

- **`main.cpp`** handles LittleFS, the track list, file streaming, I2S setup, and playback state.
- **`Ring.h`** is the shared ring buffer between the VGM reader and the playback parser.
- **`VgmCore.cpp` / `VgmCore.h`** parse VGM commands and coordinate the emulators, sample timing, looping, and mixing.
- **`Sn76489.h`** contains the SN76489 PSG emulator.
- **`ym2612.cpp` / `ym2612.hpp`** contain the Gens YM2612 emulator code.
- **`config.h`** keeps the audio pins and a few performance / buffer settings in one place.

The synth runs in a FreeRTOS task pinned to core 0, while the main Arduino loop handles file reads and serial input. This lets audio rendering continue while the next chunk of VGM data is being loaded.

## Configs

A few useful settings live in `src/config.h`:

- `Batch` — number of samples rendered before each I2S write.
- `RingSize` — size of the VGM command ring buffer.
- `LoopCacheSize` — amount of loop-head data cached to smooth out loop-point seeks.
- `PcmBankMax` — maximum memory allocated for VGM PCM data blocks.
- `YmGainQ8` and `PsgGainQ8` — relative YM2612 and PSG output levels.
- `LoopRepeats` — how many times a track's loop is replayed before it ends.
- `DmaBuffers` and `DmaFrames` — I2S DMA buffering settings.

These are tuning knobs, not magic numbers. Changing them can affect RAM usage, latency, and playback stability.

## Notes / current limitations

- This is a lightweight player project, not a full VGM playback library.
- It currently recognizes VGM files with YM2612 and/or SN76489 clock information in the header.
- VGM command support is focused on the commands needed by the current parser and emulator setup. Some files may use commands or chip features that aren't handled yet.
- PCM data blocks are buffered in RAM up to the configured limit.
- Loop playback is limited by `LoopRepeats`.
- The player expects music files to be placed in the root of LittleFS; it doesn't recursively scan folders.
- The included `partitions.csv` is designed for a flash layout that can fit the configured app and filesystem partitions. Check your module's flash size before using it.

## Credits

The YM2612 emulator is based on the **Gens** emulator code. Its original copyright and GPL license notice are included in `src/ym2612.hpp` and `src/GENS_YM2612_CREDITS.txt`.

The SN76489 emulator and the VGM playback glue are part of this project.

## Why this exists

Mostly because I like retro game console musics and wanted to see how far I could push an ESP32 with it. Turns out, it's a fun little rabbit hole.