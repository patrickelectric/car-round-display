# Car Round Display (NuttX)

Car gauges for a round display, built on NuttX master with CMake, reading a Vgate iCar Pro BLE 4.0.
The BOOT button switches between the two pages:
- Turbo boost (at startup): MAP minus barometric pressure in cbar
- Engine: ethanol %, oil pressure, km/L since the engine started, oil temperature, ignition timing and knock

- `boards/carround`: ESP32-2424S012 board, GC9A01 display on SPI2 and BLE
- `car`: the application, LVGL gauge and NimBLE central talking to the ELM327
- `nuttx`, `apps`: submodules, from forks until their fixes are merged upstream
  - `nuttx`: `car-round-display`, the ESP32-C3 SPI DMA fixes, one branch each as `fix-esp-spi-*`
  - `apps`: `fix-lvgl-fast-mem`, LVGL ignores `LV_ATTRIBUTE_FAST_MEM_USE_IRAM` without it

### Requirements
- [xPack riscv-none-elf-gcc 13.2.0-2](https://github.com/xpack-dev-tools/riscv-none-elf-gcc-xpack/releases/tag/v13.2.0-2) in `PATH`, GCC 15 does not build the Espressif HAL
- `pip install kconfiglib esptool`
- CMake and Ninja

### Build and flash
```sh
git submodule update --init
ln -sfn ../car apps/external
cmake -S nuttx -B build -GNinja -DBOARD_CONFIG=$PWD/boards/carround/configs/default
cmake --build build
ESPTOOL_PORT=/dev/ttyACM0 cmake --build build --target flash
```

The log goes to the USB-C port at 115200.

### OBD logger
Logs every request and raw reply of the adapter from a computer, only read-only requests are allowed.
The display must be off, the adapter accepts a single connection. Turn the ignition on first:
```sh
cd logger
uv run obd_logger.py
uv run obd_logger.py listen # Only the frames already on the bus, for 20 s
uv run decode.py logs/FILE.jsonl > out.csv
```
