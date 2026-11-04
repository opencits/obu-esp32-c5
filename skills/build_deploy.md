# Build and Deploy skill

ESP-IDF project (target `esp32c5`), esp-idf vendored as git submodule at `esp-idf/`. Design/architecture: `docs/design_notes.md`.

## Clone

```
git clone https://github.com/opencits/obu-esp32-c5.git
cd obu-esp32-c5
git submodule update --init --recursive
```

## One-time toolchain install

```
esp-idf/install.sh
```

## Per-shell environment

```
. esp-idf/export.sh
```

## Hardware setup (devboard only — skip for custom hardware)

The committed `sdkconfig` is currently tuned for the **Waveshare ESP32-C5-WIFI6-KIT** (WiFi/BLE only, no Ethernet, onboard LED on GPIO27) — see `docs/design_notes.md` (Waveshare ESP32-C5-WIFI6-KIT specifics) for what's been changed and why. There is **no working `sdkconfig.proto-w5500`/`sdkconfig.proto-enc28j60` copy-over path** — those files don't exist in this repo despite being referenced historically; if you need devboard Ethernet, you'll need to create one.
If you deviate from a known board/sdkconfig, set `HW_VARIANT=custom` (`idf.py menuconfig`) or you may receive incompatible OTA images.

After editing `sdkconfig` by hand, run `idf.py reconfigure` (not just `idf.py build`) — this lets esp-idf's `kconfgen` regenerate dependent symbols correctly. Hand-editing alone can leave a `bool`/`menuconfig` toggle flipped but its `select`-driven dependents stale.

## Build

```
idf.py build
```

Output dir: `cmake-build-esp32c5/` if `CMakeUserPresets.json` exists (idf.py uses its first preset), else `build/`. Check the "Running ninja in directory" line; don't flash a stale `build/*.bin`.

Board options (HW_VARIANT, SD pins, sniffer queue/task sizing, LED pin, temp sensor) live in `main/Kconfig.projbuild`, set via `idf.py menuconfig`.

## Flash + monitor

```
idf.py -p /dev/ttyACM0 -b 921600 flash monitor -b 115200
```
Replace `/dev/ttyACM0` with the actual serial device.

## FW update over the wire protocol (no esptool, no reset/boot buttons)

Via the native "USB" port, app image only (bootloader/partition table unchanged):
```
tools/esp32-test --flash cmake-build-esp32c5/obu-esp32-c5.bin
```
FW_BEGIN/DATA/END into the other OTA slot, then reboot + FW_CONFIRM (cancels rollback). ~65 KiB/s, ~30 s for 1.7 MB.

## Flash a pre-built release (no esp-idf build needed)

Still requires `esptool` from the esp-idf environment (`. esp-idf/export.sh` first).
```
esptool --chip esp32c5 -p /dev/ttyACM0 -b 921600 --before=default-reset --after=hard-reset write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 8MB \
  0x2000 bootloader_<version>.bin \
  0x8000 partition-table_8M_<version>.bin \
  0x20000 its-g5-receiver-firmware_<variant>_<version>.bin
```

## Partition layout (`partitions_8M.csv`)

Dual OTA app slots (`ota_0`/`ota_1`, 0x370000 each) for `idf.py app-flash`/OTA updates, plus a `storage` FAT region (console command history only — SD card, if present, is a separate device at `/sdcard`, not this partition).

## Waveshare ESP32-C5-Zero (4 MB, no PSRAM)

Overlay `sdkconfig.defaults.c5zero` on the committed `sdkconfig`; separate build dir + generated config so the 8 MB setup stays untouched:

```
idf.py -B build-c5zero -DSDKCONFIG=sdkconfig.c5zero -DSDKCONFIG_DEFAULTS="sdkconfig;sdkconfig.defaults.c5zero" build
idf.py -B build-c5zero -DSDKCONFIG=sdkconfig.c5zero -p /dev/ttyACM0 flash
```

`partitions_4M.csv`: ota slots 0x1D0000 each (image ~0x1AEC10, ~7% free), storage 0x40000. `HW_VARIANT=c5-zero`. LED GPIO27, antenna switch GPIO26 (`ANTENNA_EXTERNAL` selects IPEX; default onboard). Defaults only apply when `sdkconfig.c5zero` doesn't exist: delete it after editing the overlay. Waveshare's pinout image says LED=GP29 (invalid, C5 has GPIO0-28); their examples use 27. Idle LED is orange (looks red). USB-C is native USB-Serial-JTAG (303a:1001); console stays on UART0 (GPIO11/12, needs an external adapter).

## Variant switcher

`tools/idf-variant <kit|zero|xiao> [--reset] <idf.py args>` wraps the per-variant `-B`/`-DSDKCONFIG`/`-DSDKCONFIG_DEFAULTS` (e.g. `tools/idf-variant xiao -p /dev/ttyACM0 flash`). `--reset` deletes the generated sdkconfig so overlay edits apply; `--print` shows the args. `kit` = committed sdkconfig, default build dir. `xiao` = Seeed XIAO ESP32-C5 (8 MB + 8 MB PSRAM, `HW_VARIANT=xiao-c5`, `sdkconfig.defaults.xiao`, `build-xiao/`); its user LED is a plain GPIO27 LED, not WS2812, and GPIO26 is not an antenna switch.

## CLion

See `.clion-idf-env.sh` (gitignored, machine-local) for the CLion toolchain "Environment file" — `esp-idf/export.sh` alone does not reliably propagate `PATH` (toolchain bin dirs) into CLion's CMake invocation; the wrapper hardcodes the resolved values instead. Regenerate its contents by running `. esp-idf/export.sh` in a terminal and copying the new `export` lines if you upgrade the ESP-IDF toolchain version.
