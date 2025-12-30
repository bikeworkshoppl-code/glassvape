# AGENTS

Project: vapglass (PlatformIO)
Target: ESP32-S3 devkitc-1, env `esp32s3` in `platformio.ini`
Framework: Arduino
Entry point: `src/main.cpp`

Build:
- `pio run -e esp32s3`

Upload:
- `pio run -e esp32s3 -t upload`

Monitor (115200):
- `pio device monitor -e esp32s3`

Tests:
- No unit tests configured; `test/` is the default PlatformIO Test Runner folder.

Notes:
- Hardware-specific project (sensors, display, heater, fan). Avoid changing pin maps or timings unless requested.
- Source lives in `src/` and headers in `include/`.
- Ignore `*.bak` files unless explicitly asked.
<!-- BikeWorkshop - VLAPS ver. b@ta 1.01 -->
