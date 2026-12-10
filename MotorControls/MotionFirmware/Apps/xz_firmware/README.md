# `XZ-Firmware` (Stage 4)

`XZ-Firmware` is the release-profile STM32H723 firmware for the SKR Octopus Pro V1.1 X/Z/theta manipulator. It provides bounded pick-and-place sequencing, fail-safe PLC interlocking, vacuum control, encoder/I2C support, binary VisionSystem transport over USB-C CDC or `USART2`, and IWDG-supervised operation.

- Architecture: [`ARCHITECTURE.md`](ARCHITECTURE.md)
- Coding standard: [`CODING_STANDARD.md`](CODING_STANDARD.md)

## Pin map

| Function | MCU pin / connector | Configuration |
| :--- | :--- | :--- |
| PLC trigger input | `PC5` / `J40` `PROBE` | `GPIO_PULLDOWN`, 8 ms debounce; recommended 2.2 kΩ series resistor for continuous 24 V PLC margin |
| PLC Ready output | `PA8` / `J50` `FAN0` | Fail-safe: HIGH = Ready, LOW = Hold/Stop/Fault |
| Vacuum output | `PE5` / `J51` `FAN1` | 15 s hard ON cutoff; pin/port macro-overridable in `xz_board.h` |
| E-Stop | `PG15` / `J34` `STOP7` | Latched abort |
| Heartbeat / status LED | `PD15` / `FAN5` | Ready/active/fault indication |
| X axis | `TIM5`, `SPI1`, `I2C1` | `I2C1` encoder on `PB8`/`PB9` (`J73`) |
| Z axis | `TIM2`, `SPI1`, `I2C4` | `I2C4` encoder on `PB6`/`PB7` (`J43`) |
| R/theta axis | `TIM23`, `SPI1` | Provisioned rotation stepper |
| Host binary link | `PA11`/`PA12` USB-C CDC; `PD5`/`PD6` `USART2` (`J26`) | 18-byte VisionSystem frames and `D3 7E` replies |

## Build

```powershell
cmake --preset Release-XZFirmware
cmake --build --preset Release-XZFirmware --target XZ-Firmware
```

## Host tests

```powershell
just test-host-xz
```

## Diagnostics over SEGGER RTT (Channel 0 NDJSON)

`xz_board.c` emits probe-agnostic, non-blocking (`SEGGER_RTT_MODE_NO_BLOCK_SKIP`, `4096`-byte up-buffer) line-delimited JSON on RTT Channel 0 from the main superloop only. The same firmware works with SEGGER J-Link (`JLinkRTTClient` / `rtt-bridge jlink`), `probe-rs attach`, or OpenOCD `rtt server`.

| `ev` | Trigger | Fields |
| :--- | :--- | :--- |
| `boot` | Once at `fw_app_init()` | `t`, `usb`, `cfg_ok`, `dry`, `bounds`, `x_drv`, `z_drv`, `r_drv` |
| `cmd` | Valid 18 B host frame | `t`, `src` (`"usb"`\|`"uart"`), `type`, `obj`, `cls`, `x`, `y`, `ang`, `corr` |
| `rx_err` | Parser CRC/format error | `t`, `src`, `kind` (`"crc"`\|`"fmt"`), `crc_n`, `fmt_n` |
| `reply` | Every `D3 7E` TX frame | `t`, `rec` (`129`/`130`/`131`), `len`, `ok`, `seq`, `st`, `faults` |
| `state` | State, fault, PLC, vacuum, or E-Stop edge | `t`, `from`, `to`, `faults`, `homed`, `estop`, `plc`, `vac` |
| `stat` | Periodic (`XZ_BOARD_RTT_STAT_MS`, default `1000 ms`, `0` disables) | `t`, `st`, `faults`, `homed`, `x_st`, `z_st`, `x_enc`, `z_enc`, `x_agc`, `z_agc`, `x_drv`, `z_drv`, `usb_up`, `rx_ok`, `rx_err`, `rej`, `drops`, `rtt_drops` |

## Pre-hardware bring-up checklist

- **Open hardware item (M0 — Z/R direction):** Z homing direction is unverified (`XZ_BOARD_Z_INVERT_DIR = 0` vs `stallguard_cli` `invert_dir=true`); a wrong sign drives Z toward the conveyor. Jog Z and R at low current first to confirm physical direction before the first Z home.
- **Open hardware item (M2 — 128 µstep SG4 & ISR load):** Existing StallGuard4 tuning was characterized at 16 µsteps; verify `sg4_thrs_home`/`drop_ratio` and TIM ISR headroom at 128 µsteps on the bench.
- With power off, verify `J40` `PC5` pin continuity to `R46`.
- Add a 2.2 kΩ inline resistor on the 24 V PLC trigger to protect `R46` from continuous-high exposure.
- Keep `bounds_confirmed=false` and `dry_run=true` until mechanical limits and safe travel are confirmed.
