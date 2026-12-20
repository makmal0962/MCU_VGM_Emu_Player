# ESP32 VGM Player

A little VGM player running on an ESP32. It reads songs straight from flash, emulates the sound chips in software, and streams the audio out through I2S.

Goal: Play Mega Drive-style music playing on a small microcontroller.

Currently, this project supports Mega Drive-style VGM playback using the YM2612 and SN76489.

## What it does

- Plays uncompressed `.vgm` files stored in the ESP32's LittleFS flash filesystem.
- Emulates the Yamaha YM2612 FM using the Gens-based emulator and the SN76489 PSG chips in software.
- Mixes FM, YM2612 DAC, and PSG audio into 16-bit stereo PCM.
- Outputs audio at 44.1 kHz through I2S.
- Has SSD1306 OLED display and buttons UI. (work for ESP32 only)
- Automatically moves to the next track when playback finishes.
- Supports a small serial control interface for skipping tracks.
- Uses a ring buffer to stream VGM commands while the synth task keeps rendering audio.
- Caches a short chunk from the beginning of a VGM loop to help keep playback going while filesystem seeks back to the loop point.
- Reads GD3 metadata when available and prints the track information to the serial monitor.
- Prints playback state, file position, buffer status, chip clocks, and heap diagnostics to help with debugging.

It's still WIP, so compatibility and playback behavior may depend on the VGM file.

## Hardware

The default `esp32dev` environment uses these pins:

| Signal | GPIO | Override Flag |
| --- | ---: | --- |
| I2S BCLK | 27 | `PIN_I2S_BCK` |
| I2S LRCLK / WS | 25 | `PIN_I2S_WS` |
| I2S DATA OUT | 4 | `PIN_I2S_DOUT` |
| Prev btn | 16 | `PIN_BTN_PREV` |
| Play/pause btn | 18 | `PIN_BTN_PLAY` |
| Next btn | 17 | `PIN_BTN_NEXT` |
| Screen/menu btn | 19 | `PIN_BTN_MODE` |
| I2C OLED SDA | 21 | `PIN_OLED_SDA` |
| I2C OLED SCL | 22 | `PIN_OLED_SCL` |


Connect the I2S output to a compatible DAC or I2S audio module.

You can override them in using build flags in platformio.ini (eg: `-DPIN_BTN_PLAY=20`)

## Build and upload

You'll need [PlatformIO](https://platformio.org/) with the Espressif32 platform and Arduino framework.

Open the project in PlatformIO, then build:

```bash
pio run -e esp32dev
```

Upload the firmware:

```bash
pio run -e esp32dev -t upload
```

The project uses a custom partition table in `partitions.csv` and LittleFS for storing music files. The current layout includes two 1 MiB OTA app slots and a 1.875 MiB filesystem partition, so make sure your ESP32 module has enough flash for that layout.

## Music files

Drop your uncompressed `.vgm` files into the project's `data/` folder. The player scans the root of LittleFS at startup and builds a track list from the files it finds.

Upload the filesystem image with:

```bash
pio run -e esp32dev -t uploadfs
```

Then upload the firmware if you haven't already:

```bash
pio run -e esp32dev -t upload
```

The project includes a few sample files in `data/` for testing. Keep the files uncompressed and use the `.vgm` extension.

The player currently scans up to 128 tracks, with filenames limited to 47 characters plus the terminating null byte.

## Controls

Open the serial monitor at **115200 baud**.

| Key | Action |
| --- | --- |
| `n` | Skip to the next track |
| `p` | Go to the previous track |

Playback starts automatically after boot. The track list, current track, metadata, and playback diagnostics are printed to the serial monitor.

## How playback is organized

The firmware uses two FreeRTOS tasks with a simple producer-consumer setup:

- The Arduino `loop()` on core 1 handles LittleFS, scans the playlist, reads VGM data, fills the ring buffer, and services loop-point seeks.
- The synth task pinned to core 0 consumes the ring buffer, interprets VGM commands, renders the emulated chips, mixes the samples, and writes audio to I2S.

The file-reading side owns the LittleFS file. The audio task does not perform filesystem operations, so playback can continue while the next chunk of VGM data is being loaded.

When a track reaches its loop point, a small loop cache lets the synth continue playing while the reader seeks back and refills the ring buffer. This is intended to hide the filesystem seek delay, though the result can still depend on the VGM and buffer settings.

## Source structure

The project is split into a few main parts:

- **`main.cpp`** handles LittleFS, playlist scanning, file streaming, loop-cache refills, I2S setup, playback state, serial controls, metadata output, and the file-read LED pulse.
- **`Ring.h`** is the shared single-producer/single-consumer ring buffer between the VGM reader and playback parser. It also handles loop-cache handoff and seek requests.
- **`VgmCore.h` / `VgmCore.cpp`** parse VGM commands and coordinate the YM2612 and SN76489 emulators, sample timing, looping, PCM stream playback, and mixing.
- **`Sn76489.h`** contains the SN76489 PSG emulator, including tone/noise generation and attenuation handling.
- **`VgmMetadata.h` / `VgmMetadata.cpp`** read GD3 tags and print the available track metadata.
- **`ym2612.cpp` / `ym2612.hpp`** contain the Gens-based YM2612 emulator code.
- **`config.h`** keeps the I2S pins and performance, audio-mix, buffer, memory, and playlist settings in one place.
- **`GENS_YM2612_CREDITS.txt`** contains the attribution and license information for the YM2612 emulator.

## Configs

A few useful settings live in `src/config.h`:

- `Batch` — number of samples rendered before each I2S write.
- `RingSize` — size of the VGM command ring buffer. It must remain a power of two.
- `LoopCacheSize` — amount of loop-head data cached to smooth out loop-point seeks.
- `PcmBankMax` — maximum memory allocated for VGM PCM data blocks.
- `YmGainQ8` and `PsgGainQ8` — relative YM2612 and PSG output levels, using Q8 fixed-point values (`256` = 1.0).
- `LoopRepeats` — how many additional passes through a track's loop section are played before it ends.
- `DmaBuffers` and `DmaFrames` — I2S DMA buffering settings.

These are tuning knobs, not magic numbers. Changing them can affect RAM usage, latency, and playback stability. Also keep `Batch` within the YM2612 emulator's supported update length.

## Notes / current limitations

- This is a lightweight player project, not a full VGM playback library.
- It currently recognizes VGM files with YM2612 and/or SN76489 clock information in the header.
- VGM command support is focused on the commands handled by the current parser and emulator setup. Some files may use commands or chip features that aren't supported yet.
- YM2612 DAC PCM data is buffered in RAM up to the configured limit.
- The current PCM stream handling is focused on the YM2612 DAC stream.
- Loop playback is limited by `LoopRepeats`.
- The player expects music files to be placed in the root of LittleFS; it doesn't recursively scan folders.
- The included `partitions.csv` is designed for a flash layout that can fit the configured app and filesystem partitions. Check your module's flash size before using it.

## TODO

- Add SD card support
- Add file browser

## Credits

The YM2612 emulator is based on the **Gens** emulator code. Its original copyright and GPL license notice are included in `src/ym2612.hpp` and `src/GENS_YM2612_CREDITS.txt`.

The SN76489 emulator and the VGM playback glue are part of this project.

## Why this exists

Mostly because I like retro game console musics and wanted to see how far I could push an ESP32 with it. Turns out, it's a fun little rabbit hole.
