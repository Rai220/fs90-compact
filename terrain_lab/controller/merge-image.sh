#!/bin/sh
set -eu
cd "$(dirname "$0")"
core=${PLATFORMIO_CORE_DIR:-"$HOME/.platformio"}
out=.pio/build/esp32dev
"${PYTHON:-python3}" "$core/packages/tool-esptoolpy/esptool.py" --chip esp32 merge_bin -o Terrain_ESP32_4MB.bin \
  --flash_mode dio --flash_freq 40m --flash_size 4MB \
  0x1000 "$out/bootloader.bin" 0x8000 "$out/partitions.bin" \
  0xe000 "$core/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin" 0x10000 "$out/firmware.bin"
