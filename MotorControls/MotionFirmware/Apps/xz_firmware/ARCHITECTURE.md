# `XZ-Firmware` Stage 4 Architecture Specification

**Target:** STM32H723ZET6 (ARM Cortex-M7, BTT SKR Octopus Pro V1.1)  
**Artifact:** `XZ-Firmware.elf` / `.hex` / `.bin` (`FIRMWARE_APP=xz_firmware`)  
**Standard:** `CODING_STANDARD.md` (strict C11, zero heap, bounded loops, exhaustive FSMs, host-testable pure core)

---

## 1. Module Architecture (Pure Core vs. STM32H723 BSP)

Pure core modules (`Inc/xz_*.h`, `Src/xz_*.c`) MUST NOT include `stm32h7xx_hal.h` or CMSIS headers; they compile identically on x86_64 host CTest and ARM Cortex-M7.

| Layer | Module | Responsibility |
| :--- | :--- | :--- |
| **Pure Core** | `xz_types.h`, `xz_config.h` | Fixed-width types, `xz_err_t` (`XZ_NODISCARD`), heap poisoning, physical constants & default safe config (`bounds_confirmed = false`, `dry_run = true`). |
| **Pure Core** | `xz_safety_io.h/.c` | Debounced PLC trigger input (`PC5`, default `8 ms`), fail-safe PLC Ready predicate (`FAN0`/`PA8`), vacuum solenoid controller (`max_on_ms = 15000`, immediate `force_off`). |
| **Pure Core** | `xz_kinematics.h/.c` | Integer-safe X (`64 usteps/0.1 mm`), Z (`320 usteps/0.1 mm`), R (`round(corr_01deg * 64 / 9)` folded to `[-1800, 1800]`), soft-limit bounds, `class_id` bin selection (`0`=non-elco→reject bin, `1`=Elco Benar→pass bin, `2`=Elco Terbalik→rotate+pass bin; matches `communication_protocol.md`). |
| **Pure Core** | `xz_protocol.h/.c` | 18-byte `VisionSystem` Host→STM32 parser (`AA 55 ... CRC16-CCITT ... 0D 0A`) with `corr_01deg ∈ [-1800, 1800]`, inter-byte timeout resync, duplicate `obj_id` suppression window, and `D3 7E` binary reply encoder (`STATUS` 116 B, `HOME_RESULT` 124 B, `COMMAND_RESULT` 356 B). |
| **Pure Core** | `xz_watchdog.h/.c` | 4-bit liveness supervisor (`SEQ | ENCODER | PLC | COMMS`); authorizes `IWDG1` kick only when all subsystems report within deadline. |
| **Pure Core** | `xz_sequencer.h/.c` | Exhaustive 18-state pick-and-place FSM driven via `xz_seq_ops_t` vtable. `STATUS.state` is emitted in the wire encoding of `motion_diagnostics_design.md` (`0`=boot/unhomed, `1`=homing, `2`=ready, `3`=moving incl. `WAIT_PLC`, `4`=aborted/`ESTOP`, `5`=fault), not the internal enum value. |
| **STM32 BSP** | `xz_board.h`, `xz_board.c` | Implements `fw_app_init()`, `fw_app_poll()`, `fw_app_tim_irq(axis)`, `fw_app_error_handler()`, `HAL_GPIO_EXTI_Callback()`. Binds `TIM2`/`TIM5`/`TIM23` (`stepgen.c` + `motion_profile.c`), `SPI1` (`tmc_axis.c` + `stall_detect.c`), `I2C1`/`I2C4` (`as5600` + Sector 3 `CAL_FLASH` LUTs), `PC5`/`PA8`/`PE5` GPIOs, `USART2` + `USB-C CDC` (`Apps/usb_cdc/`), and `IWDG1` (~1 s timeout). |

---

## 2. System FSM & Transitions

```text
BOOT -> UNHOMED -> HOMING_Z -> HOMING_X -> READY
                                             │ (valid PICK accepted)
                    ┌────────────────────────┘
                    ▼
          [WAIT_PLC (if enabled)] -> MOVE_X_PICK -> MOVE_Z_PICK_DOWN
                                                        │
                    ┌───────────────────────────────────┘
                    ▼
           VACUUM_GRIP -> MOVE_Z_PICK_UP -> [ROTATE_R (if class 2 & |corr|>0)]
                                                        │
                    ┌───────────────────────────────────┘
                    ▼
        MOVE_X_PLACE -> MOVE_Z_PLACE_DOWN -> VACUUM_RELEASE -> MOVE_Z_PLACE_UP -> RETURN_STANDBY -> READY

Any state ──(E-Stop PG15)──────────────► ESTOP (latched)
Any state ──(axis/vac/timeout fault)───► FAULT (latched)
ESTOP/FAULT ──(explicit clear + healthy)► UNHOMED
```

---

## 3. Testable Fail-Safe Invariants

1. **Boot & Fault Safe Outputs:** On boot, reset, `FAULT`, `ESTOP`, or `fw_app_error_handler()`, hardware outputs are immediately forced via atomic `BSRR`:
   - `TMC_ENN0/1/2` = **HIGH** (motors disabled), `TMC_STEP0/1/2` = **LOW**.
   - `XZ_VACUUM` (`PE5` / `FAN1` default, overridable via `XZ_VACUUM_GPIO_Port`/`XZ_VACUUM_Pin`) = **LOW** (de-energized).
   - `XZ_PLC_READY` (`PA8` / `FAN0`) = **LOW** (conveyor hold / not ready).
2. **Fail-Safe PLC Ready Polarity:** `XZ_PLC_READY` (`PA8`) is **HIGH** *only* when `state == XZ_STATE_READY && homed_mask == 0x03U && !fault && !estop`. Any reset, fault, E-Stop, or active pick drives it **LOW**.
3. **Motion Gating:** `PICK` commands are rejected (`DIAG_NOT_HOMED` / `DIAG_CONFIG_INVALID` / `DIAG_REJECTED`) until both Z and X are homed, `bounds_confirmed == true`, coordinates are inside soft limits, and the sequencer is `READY`.
4. **Dry-Run Protection:** When `dry_run == true` (default at boot until explicitly armed), `VACUUM_GRIP` never energizes the vacuum output and Z stays at `safe_z_01mm`.
5. **Vacuum Hard Timeout:** Vacuum cannot remain energized longer than `max_on_ms` (default `15000 ms`); expiry forces vacuum OFF and latches `FAULT`.
6. **Watchdog Liveness:** `IWDG1` (~1 s) is kicked exclusively in the main superloop after all 4 subsystem liveness bits are set; never in an ISR.

---

## 4. Hardware Resource & Pin Ownership (Octopus Pro V1.1)

| Resource | Assignment | Notes |
| :--- | :--- | :--- |
| `TIM2` / `TIM5` / `TIM23` | Z / X / R step timers (`fw_app_tim_irq(0/1/2)`) | NVIC prio 2 / 1 / 0 (step ISRs highest) |
| `SPI1` (`PA5`/`PA6`/`PA7`) | Shared TMC2240 bus (`CS0` `PD11`, `CS1` `PC4`, `CS2` `PC6`) | Mode 3, 3.125 MHz |
| `I2C1` (`PB8`/`PB9`), `I2C4` (`PB6`/`PB7`) | X and Z AS5600 encoders + Sector 3 `CAL_FLASH` LUTs (`0x08060000`) | 64-bit unwrap reads guarded by PRIMASK save/restore |
| `USB1_OTG_HS` (`PA11`/`PA12`) + `USART2` (`PD5`/`PD6`) | Binary 18-byte `VisionSystem` host link (`D3 7E` replies) | USB-CDC uses DWC2 FIFO mode (no DMA cache hazard) |
| `PC5` (`J40` PROBE) | PLC 24 V "Part Ready" input (`GPIO_PULLDOWN`, `EL357C` opto + external `2.2 kΩ` series R) | Debounced `8 ms` default |
| `PA8` (`J50` `FAN0`) | PLC Ready fail-safe output (`ES3400` low-side MOSFET, `10 kΩ` gate pull-down) | `HIGH` = Ready, `LOW` = Busy/Hold |
| `PE5` (`J51` `FAN1`, macro-overridable) | Vacuum solenoid output (`ES3400` + `SS2FH` flyback diode) | `__HAL_RCC_GPIOE_CLK_ENABLE()` in `fw_app_init()` |
| `PG15` (`B1` / `STOP7`) | E-Stop (`EXTI15_10`, falling edge) | Immediate abort + latch `XZ_STATE_ESTOP` |
| `PD15` (`LD2` / `FAN5`) | Heartbeat / fault status LED | `1 Hz` Ready, `4 Hz` Active, fast blink Fault |
| `IWDG1` | Hardware Independent Watchdog (~1 s LSI timeout) | Kicked only via `xz_watchdog` in superloop |
