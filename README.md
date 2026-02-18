# MP3 Player ESP32 Project

This is a basic ESP32 project that combines SD card functionality and Bluetooth connectivity.

## Features

- Mounts an SD card via SPI and reads text from a file (`/sdcard/hola.txt`).
- Initializes Bluetooth Classic and discovers/connects to a hard-coded Bluetooth device address.
- Prints the read text to the console.

## Configuration

- SD card pins are configured in `sdkconfig.defaults`.
- Bluetooth is set to Classic BT only.
- Hard-coded target BDA in `main.c`: `{0x00, 0x11, 0x22, 0x33, 0x44, 0x55}` (replace with actual device address).

## Building

Use ESP-IDF to build and flash:

```bash
idf.py build
idf.py flash
idf.py monitor
```

## Notes

- Ensure SD card is inserted and formatted with FAT filesystem.
- Update the hard-coded BDA to match your target Bluetooth device.
- This is a first version with basic functionality.