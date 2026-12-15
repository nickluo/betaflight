# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Betaflight is flight-controller firmware for multi-rotor and fixed-wing craft, written in C (gnu17) and cross-compiled for ARM Cortex-M MCUs (STM32 F4/F7/G4/H5/H7/N6, APM32, AT32, X32, plus RP2040 and ESP32). It runs on bare metal with no RTOS. A Docker devcontainer (`.devcontainer/`) provides a consistent build environment.

## Build commands

First-time setup: cross toolchains are auto-downloaded into `tools/` by `mk/tools.mk` on first build. `make help` lists all targets.

Two mutually exclusive build modes:

- `make CONFIG=<BOARD>` — build a real board. Board configs live in the `src/config` submodule (from github.com/betaflight/config); run `make configs` first to hydrate it. The board's `config.h` supplies `FC_TARGET_MCU`, which selects the underlying MCU target.
- `make TARGET=<MCU>` — build a generic MCU target (e.g. `STM32F405`, `STM32H743`, `SITL`), defined by `src/platform/<PLATFORM>/target/<TARGET>/target.mk`.

Useful targets:

- `make targets` — list all valid MCU targets; `make all_configs` / `make configs` for board configs
- `make hex` / `make binary` / `make uf2` / `make exe` (with `TARGET=`/`CONFIG=`) — explicit output formats; plain `make TARGET=X` picks the platform default (`fwo`)
- `make clean` (needs `TARGET=`/`CONFIG=`), `make clean_all`, `make test_clean`
- `make <TARGET>_flash`, `make dfu_flash`, `make tty_flash` — flash to hardware (`SERIAL_DEVICE` auto-detected)
- `DEBUG=GDB` for a debuggable build (`-Og`, no LTO); `DEBUG=INFO` for symbols with full optimization
- `make version` — print firmware version (from `src/main/build/version.h`)

Firmware builds use `-Wall -Wextra -Werror` — code must compile warning-free.

## Tests and checks

CI runs `make EXTRA_FLAGS=-Werror checks` and `make EXTRA_FLAGS=-Werror test-all`; run both before pushing.

- `make test` — run the unit test suite
- `make test_<name>_unittest` — run/build a single test, e.g. `make test_pid_unittest` (name matches `src/test/unit/<name>_unittest.cc`)
- `make test-all` — includes per-target expanded tests; `make test-representative` — one variant of each expanded test
- `make checks` — repo sanity checks: every `.c` under `src/main` must include `"platform.h"`; `FAST_DATA`/`FAST_DATA_ZERO_INIT` usage rules; stale submodule path detection
- Unit tests compile on the host with **clang-18** (falls back to `clang`; gcc is experimental) against vendored GoogleTest (`lib/test/gtest`). Host packages needed: `clang-18`, `libblocksruntime-dev`. Test binaries land in `obj/test/`.

### SITL (simulator, no hardware needed)

`make TARGET=SITL` produces a native executable at `obj/main/betaflight_SITL.elf` that runs directly on the host. `src/test/sitl/sitl_harness.py` drives it end-to-end (UDP RC in, motor/FDM out, MSP introspection).

## Architecture

Layering, top to bottom:

- `src/main/fc/` — firmware core: startup/init (`init.c`, `core.c`), the task table (`tasks.c`), arming/safety state machine (`runtime_config.c`), RC sticks/modes (`rc_controls.c`, `rc_modes.c`)
- `src/main/scheduler/` — cooperative priority scheduler. There is no main loop or RTOS: everything is a task from `fc/tasks.c`, with gyro sampling + PID as the timing-critical high-rate path
- Feature domains under `src/main/`: `flight/` (PID controller, mixer, IMU fusion, GPS rescue, altitude hold/autopilot), `rx/` (receiver protocols: CRSF/ELRS, SBUS, Spektrum...), `sensors/` (gyro/acc/baro/compass/rangefinder...), `io/` (GPS, LED strip, beeper, displayports, serial), `msp/` (protocol server used by the Betaflight configurator), `telemetry/`, `osd/`, `blackbox/` (flight logger), `cms/` (OSD menu system), `msc/` (USB mass-storage config)
- `src/main/pg/` — **parameter groups (PG)**: the config system. Every persisted settings struct is registered via `PG_REGISTER` with a versioned parameter-group number. CLI (`cli/settings.c`) and MSP both read/write PGs; `config/` persists them to flash/EEPROM. When you change a PG struct's layout, bump its version so old configs reset cleanly. `make test` runs `check-pg-ids` to catch duplicate IDs
- `src/main/drivers/` — portable peripheral drivers (buses, DShot, serial, sensors) that dispatch to MCU-specific implementations under `src/platform/<PLATFORM>/` (e.g. `bus_spi_ll.c` vs `bus_spi_stdperiph.c`), with DMA routing through `dma_reqmap`
- `src/platform/<PLATFORM>/` — per-vendor layer: `mk/<FAMILY>.mk` (toolchain/SDK, flags, source lists), `target/<TARGET>/` (per-MCU pin/timer definitions + `target.mk`), linker scripts, startup code
- `src/main/target/` — shared header fragments (`common_pre.h`/`common_post.h`) that board `config.h` files compose; `src/main` code must stay target-independent
- `lib/main/` — vendored C libraries (CMSIS, FatFS, MAVLink, dyad...); `lib/modules/` — vendor SDK submodules (mostly `update = none`, hydrated per-platform on demand by the build)
- `src/test/unit/` — GoogleTest suites; each test registers its sources via `<name>_unittest_SRC`/`_DEFINES`/`_INCLUDE_DIRS` in `src/test/Makefile` (`_EXPAND` re-runs a test per target). Host-side stubs live in `src/test/unit/platform.h` and `target.h`

Build flow: root `Makefile` → `mk/*.mk` (tools, config resolution, sources) → `src/platform/<PLATFORM>/mk/<FAMILY>.mk` → `target/<TARGET>/target.mk`. With `CONFIG=`, `mk/config.mk` resolves the board's `config.h`, extracts `FC_TARGET_MCU`/`HSE`/VMA settings, and drives the rest of the build.

Coding style: K&R braces, 4-space indent — see <https://betaflight.com/docs/development/CodingStyle>.
