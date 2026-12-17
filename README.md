# ESP32 VGM player: LittleFS flash + I2S DAC

- Put `.vgm` files (uncompressed) in `data/`, then `pio run -e esp32dev -t uploadfs` and `pio run -e esp32dev -t upload`.
- I2S (esp32dev): BCK GPIO26, WS GPIO25, DOUT GPIO22. ESP32-S3 env: 5 / 6 / 7. Override with `-DPIN_I2S_*` in `platformio.ini`.
- Serial 115200: `n` next, `p` previous.
- Synth runs in a task on core 0; file streaming runs in `loop()` on core 1.
- `data/test.vgm` is a synthetic FM + PSG + DAC test tune.
