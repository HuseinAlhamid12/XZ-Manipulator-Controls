# MotionFirmware — StallGuard4 Interactive CLI Profile (`stallguard_cli`)

Interactive **STM32H723ZET6 (`BIGTREETECH SKR Octopus Pro V1.1`)** firmware profile that drives the three NEMA 17 axes (**X**, **Z**, and **R / Theta**) through **Trinamic TMC2240** drivers (`SPI1` + STEP/DIR), reads dual **AS5600** magnetic encoders (`I2C1` & `I2C4` concurrent IT with `CAL_FLASH` LUTs), and streams unified 24-channel telemetry at up to 1000 Hz over **SEGGER RTT Channel 1**.

> [!IMPORTANT]
> **`stallguard_cli`** (built as `MotionFirmware_StallGuardCLI.*` / `Release-StallGuard`) is the **bench and characterization harness** — it has an ASCII console + SEGGER RTT Ch 1 stream and **no** 18-byte `VisionSystem` (`0xAA 0x55`) UART parser. Conversely, the binary vision executor (`Apps/motion_diagnostics`, see [`../motion_diagnostics/README.md`](../motion_diagnostics/README.md)) does **not** include the delay-compensated slip watchdog, end-of-move micro-trim, `TIM23` R-axis, or 500 Hz RTT Ch 1 telemetry. **Architecture decision:** `stallguard_cli` remains the bench/commissioning firmware while loaded gantry mechanics are validated; once finalized, a unified production release firmware (**`XZ-MotionFirmware`**) will combine these proven motion modules with the 18-byte `VisionSystem` UART ingress.

The application features two-end **StallGuard4** sensorless homing, travel measurement, delay-compensated slip supervision, end-of-move micro-trim, non-blocking `TIM23` rotation, and continuous `soft`/`bounce` cycle modes over an interactive ASCII console (`USART2` + USB-CDC + SEGGER RTT Ch 0).

---

## 1. Hardware Mapping

Full wiring schematics, pinouts, and power distribution rules:  
👉 **[`docs/hardware/wiring.md`](../../../../docs/hardware/wiring.md)**

### Axis Mapping Summary
*(Configured in `Apps/stallguard_cli/Inc/app_config.h` and `Apps/stallguard_cli/Src/app_config.c`)*

| Axis | Driver Socket | CS | STEP | DIR | ENN | Step Timer | AS5600 Bus |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **0 = Z** (T8x8 Lead Screw, 400 µsteps/mm) | TMC2240 #0 (`MOTOR1`) | `PD11` | `PG0` | `PG1` | `PF15` | `TIM2` | `I2C4` (`PB6` SCL, `PB7` SDA on `J43`) |
| **1 = X** (GT2 20T Belt, 80 µsteps/mm) | TMC2240 #1 (`MOTOR0`) | `PC4` | `PF13` | `PF12` | `PF14` | `TIM5` | `I2C1` (`PB8` SCL, `PB9` SDA on `J73`) |
| **2 = R / Theta** (End-Effector Rotation) | TMC2240 #2 (`MOTOR2_1`) | `PC6` | `PF11` | `PG3` | `PG5` | `TIM23` | Open-loop (`MSCNT` phase-locked) |

- **Shared `SPI1`** (Mode 3, 3.125 MHz): `PA5` (SCK), `PA6` (MISO), `PA7` (MOSI).
- **Console / Telemetry:** ASCII CLI on `USART2` (`PD5`/`PD6` on `J26` @ `115200 8N1`), non-blocking USB-CDC, and **SEGGER RTT Channel 0**; high-rate unified 24-channel telemetry (10–1000 Hz, `32 KB` `NO_BLOCK_SKIP`) on **SEGGER RTT Channel 1**.
- **Button `B1` / LED `LD2`:** `B1` on `PG15` (`STOP7` `J34`), `LD2` on `PD15` (`FAN5` LED `D27`).

> [!NOTE]
> The thesis document (TA 2026, Tables 3.8/3.9 and Section 3.6.2) assigns motor 0 to X and uses legacy F446 encoder buses (`I2C1`/`I2C3`). This firmware follows the SKR Octopus Pro V1.1 wiring in `docs/hardware/wiring.md`. If your physical encoder connections are swapped, `stallguard_cli` detects the mismatch during homing and logs `[ENC] ... swap the encoder buses`.

---

## 2. Toolchain & Prerequisites

- **Arm GNU Toolchain** (`arm-none-eabi-gcc` 14.2+ or 15.3+)
- **CMake** (v3.22+)
- **Ninja** build system
- **Clang / LLVM-MinGW or GCC** (for running host simulation unit tests)
- **SEGGER J-Link** (`probe-rs`, `flash.cmd`, or `flash_dfu.cmd` via STM32CubeProgrammer)

---

## 3. Build & Flash

Run from `MotorControls\MotionFirmware\` (the firmware root containing `CMakePresets.json`):

### Target Cross-Compilation (STM32H723ZET6)
```powershell
# Build with Debug-StallGuard preset (sets MotionFirmware.hex = stallguard_cli,
# and also emits build\Debug-StallGuard\MotionFirmware_StallGuardCLI.hex):
cmake --preset Debug-StallGuard            # or Release-StallGuard
cmake --build --preset Debug-StallGuard

# Note: even under the default `Debug` preset, `MotionFirmware_StallGuardCLI.hex`
# is built side-by-side in `build\Debug\`.
```

### Flashing to Target MCU via J-Link
```powershell
# Explicitly flash the stallguard_cli image via flash_stallguard_cli.jlink:
.\flash.cmd stallguard
```

### Host Simulation Unit Tests
Exhaustive host unit tests (4 CTest suites: `test_motion_profile`, `test_units`, `test_axis_ctrl`, and `test_lut_cal`) verifying the trapezoidal planner, StallGuard4 detector, encoder unwrap, CW+CCW LUT calibration + NOR-mock Flash persistence, TMC2240 math, console parser, and closed-loop homing/fault/5 ms-lagged slip-watchdog/end-of-move-trim simulation (supports `clang` or `gcc`):
```powershell
cmake -S Apps\stallguard_cli\tests -B Apps\stallguard_cli\tests\build-host -G Ninja -DCMAKE_C_COMPILER=clang
cmake --build Apps\stallguard_cli\tests\build-host
ctest --test-dir Apps\stallguard_cli\tests\build-host --output-on-failure
```

---

## 4. Operation & User Interface

1. **Power Up:** Power the SKR Octopus Pro V1.1 and the 24V motor supply (order does not matter: drivers that do not respond are polled every 0.5 s; `LD2` on `PD15`/`FAN5` blinks at 1 Hz until detected).
2. **Start Cycle:** Press **Button `B1` (`PG15`/`STOP7`)** (or type `start` in console): Z-axis homes first, then X-axis homes, followed by active cycling.
3. **Pause / Stop:** Press **`B1`** again to decelerate and hold position; press again to resume.
4. **Drivers Off / Emergency:** Long-press **`B1`** for 1.5 s to immediately disable both driver power stages (ENN high). Short press clears active faults.

### Onboard Status LED (`LD2` on `PD15` / `FAN5`) Signals
| LD2 Pattern | Meaning |
| :--- | :--- |
| **1 Hz Blink** | Waiting for TMC2240 power/SPI (VM supply off or disconnected) |
| **Short flash every 2 s** | Standby / Idle |
| **4 Hz Blink** | Homing in progress |
| **Solid ON** | Cycling / Active motion |
| **0.5 Hz Blink** | Paused, homed, and holding position |
| **10 Hz Rapid Blink** | Fault state (check console for error code) |

---

## 5. Console & Telemetry Commands

Connect to `USART2` (`PD5`/`PD6` on `J26` @ 115200 8N1) or open SEGGER RTT Terminal 0:

| Command | Action |
| :--- | :--- |
| `help` | List available commands |
| `status` | State, position, encoder readings, SG4 load, CS_ACTUAL, and temperatures |
| `start` / `stop` | Home if needed and cycle / decelerate and hold |
| `home` | Re-home all axes |
| `off` | Disable driver stages (ENN HIGH) |
| `clear` | Clear fault state; drivers are re-initialized automatically |
| `mode soft\|bounce` | Toggle between soft-limit step cycling and StallGuard4 hard-stop bouncing |
| `move <axis> <mm>` | Move a homed axis to an absolute position (e.g. `move z 42.5`) |
| `set <axis> <param> <val>` | Runtime tuning (e.g. `set x hspeed 80`). Typing `set` lists all tunable parameters |
| `get [axis]` | Display all active configuration parameters |
| `diag [axis]` | Dump TMC2240 registers, StallGuard load values, and encoder diagnostics (including LUT status, live 20 Hz PLL velocity `vel ... deg/s`, peak following error, and end-of-move `trims` count) |
| `log 0\|1\|2` | Set telemetry level: 0 = events only, 1 = +status every 250 ms, 2 = +SG4 trace |
| `cal_lut <axis> [h]` | Run 50-stop CW+CCW AS5600 sweep (`1 rev`), build Fourier LUT (`h=1..8`, default `4`), save to STM32H7 Flash Sector 3 (`CAL_FLASH`), and activate in RAM (refused unless all axes are idle; emits `[CAL_LUT] <ax>: DONE ...` or `ERR ...`) |
| `lut_status [axis]` | Show STM32H7 Flash Sector 3 (`0x08060000`) append-only slot metadata, active RAM LUT CRC32/monotonicity, and `vel_dps` (`[LUT]` `key=value` format) |
| `lut_clear <axis\|all>` | Clear one axis (append-only RMW) or erase Sector 3 (`all`) and disable RAM LUT (refused unless all axes are idle; emits `[CAL_LUT] <ax\|all>: OK\|ERR action=clear err=...`) |

> **Next Bench Steps:** See [`docs/testing/records/as5600_x_fixed_enclosure_20261208/README.md` §4](../../../../docs/testing/records/as5600_x_fixed_enclosure_20261208/README.md#4-hardware-pending-verification-checklist) for the hardware-pending `cal_lut` / Flash Sector 3 / PLL verification checklist.

---

## 6. How It Works

### A. StallGuard4 Sensorless Homing (Z first, then X)
1. **Prep (Homing Profile):** StealthChop2 enabled (`TPWMTHRS=0`), reduced current with `IHOLD=IRUN`, CoolStep off, SG4 active above half-seek speed via `TCOOLTHRS`, and compensation filter enabled. Standstill for 250 ms for StealthChop auto-tuning (AT#1).
2. **Back-off:** Moves a few millimeters away from the first end (running start, AT#2).
3. **Seek 1:** Constant speed toward the first end (Z: MAX/up, X: MIN). Stall confirmed by: TMC2240 SPI status byte (`sg2`), absolute SG4 threshold, or SG4 drop below `sgratio × baseline`. AS5600 encoder step-loss detection acts as redundant backup.
4. **Retract & Seek 2:** Traverses full axis to the opposite end. Calibrates encoder ratio and records true travel distance.
5. **Coordinate Zeroing:** MIN end set to $0.0\ \text{mm}$; soft limits set to `[margin, travel - margin]`. Switches to RUN current profile.

### B. Cycle Modes, Delay-Compensated Slip Watchdog & End-of-Move Trim
- **`soft` (Default):** Smooth trapezoidal moves between soft limits, strictly counted in microsteps without contacting hard stops.
- **`bounce`:** Repeatedly seeks into hard stops using StallGuard4. Logs deviation from homed travel, providing automated repeatability verification (Thesis Section 3.7.3).
- **Delay-Compensated Slip Watchdog (`axis_ctrl.c`):** Maintains a 32-entry 1 ms stepgen position ring buffer (`delayed_cmd_pos`) to compare each fresh AS5600 reading against the recorded commanded trajectory shifted back by the measured per-axis group delay (`enc_lag_ms`: `5.06 ms` Z, `4.82 ms` X; `enc_lag_tol_ms = 0.5 ms`). Used during both runtime following-error supervision (`AX_FAULT_STEP_LOSS` at 2 fullsteps + `0.5 ms × |v|`) and `SEEK2` encoder-ratio calibration.
- **End-of-Move Closed-Loop Micro-Trim (`AX_ST_MOVE_SETTLE` / `"MOVE-SETTLE"`):** When `enc_trim_enable = true` and a homed `move` stops with a calibrated encoder, waits `enc_trim_settle_ms` (`20 ms`), reads a fresh settled AS5600 sample, and if `enc_trim_deadband_steps` (`2`) `< |target - enc_pos| <= enc_follow_err_steps` (up to `enc_trim_max_attempts = 2`), re-syncs stepgen to the encoder position and executes a gentle bounded correction move. Status is exposed via `diag` (`trims N (+/-M ustep)`).

---

## 7. Firmware Architecture & Source Modules

```text
MotorControls/MotionFirmware/
├── Apps/stallguard_cli/
│   ├── Inc/ & Src/
│   │   ├── motion_profile.c/.h  # Integer trapezoidal planner & step sequencer (Host tested)
│   │   ├── stepgen.c/.h         # TIM2 (Z), TIM5 (X), and TIM23 (R) update ISRs for step pulse generation
│   │   ├── stall_detect.c/.h    # StallGuard4 blanking, baseline EMA, and confirmation logic
│   │   ├── axis_ctrl.c/.h       # Homing, cycling, delay-compensated slip watchdog, MOVE-SETTLE trim, fault FSM
│   │   ├── axis_hw.c/.h         # Hardware binding for timer/GPIO/SPI/I2C axes
│   │   ├── tmc_calc.c/.h        # Current scaling, register math, and chopper configs
│   │   ├── tmc_axis.c/.h        # TMC2240 register configuration and health diagnostics
│   │   ├── enc_track.c/.h       # AS5600 multi-turn angle unwrapping
│   │   ├── encoder.c/.h         # Concurrent dual-I2C IT AS5600 driver, CAL_FLASH LUTs & bus recovery
│   │   ├── console.c/.h         # DMA UART, non-blocking USB-CDC & SEGGER RTT Ch 0 CLI console
│   │   ├── cmd_parse.c/.h       # Tokenizer & command line interpreter
│   │   └── app.c / app_config.c # Sequencing, non-blocking R-axis FSM, 24-ch RTT Ch 1 stream, B1 button
│   └── tests/                   # Complete host CTest simulation harness (incl. 5 ms lag & trim tests)
├── Core/                        # Shared CubeMX H723 initialization (clock, GPIO, SPI1, USART2, I2C1/I2C4, TIM2/5/23)
└── cmake/                       # Arm toolchain definitions and CubeMX build scripts
```

---

## 8. Safety & Interlocks

- **Power-Stage Standby:** Driver `ENN` is asserted HIGH (outputs disabled) upon reset, in `Error_Handler()`, and during fault conditions.
- **Over-Travel Bounds:** All motion is constrained by `max_travel_mm` inside the step interrupt service routine; missed stalls trigger software timeouts before mechanical damage can occur.
- **Hot-Plugging Prohibition:** Never disconnect or reconnect stepper motors while the 24V supply is energized.
