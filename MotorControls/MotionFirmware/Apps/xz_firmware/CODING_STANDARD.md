# `XZ-Firmware` Bare-Metal C11 Coding Standard

**Target Platform:** STM32H723ZET6 (ARM Cortex-M7, BTT SKR Octopus Pro V1.1)  
**Toolchain:** `arm-none-eabi-gcc` 15.x, CMake/Ninja, `clang-tidy`, host C11 CTest suite  
**Scope:** All project-owned C11 sources under `MotorControls/MotionFirmware/Apps/xz_firmware/`. Vendor code (`STM32CubeH7` HAL, CMSIS, TinyUSB, SEGGER RTT) is excluded from `-Werror`.

Rules are tagged **[REQUIRED]** (CI/review blocker) or **[RECOMMENDED]**.

---

## 1. Compiler Flags & Static Analysis Baseline

### 1.1 Mandatory Compiler Flags (`xz_firmware` sources) **[REQUIRED]**
```cmake
-std=c11 -Wall -Wextra -Werror -Wpedantic
-Wshadow -Wconversion -Wsign-conversion -Wdouble-promotion
-Wundef -Wstrict-prototypes -Wmissing-prototypes -Wold-style-definition
-Wswitch-enum -Wswitch-default -Wimplicit-fallthrough=3
-Wvla -Wcast-qual -Wnull-dereference -Wformat=2
-Werror=implicit-function-declaration
-fno-common -fno-math-errno -fstack-usage -Wstack-usage=1024
```
- **Host Unit Tests:** Must compile cleanly under host C11 (`clang` or `gcc`) with the same strict warning set (minus `-fstack-usage` / `-Wstack-usage` when compiling with Clang).

### 1.2 `clang-tidy` Baseline **[REQUIRED]**
Enforced via `Apps/xz_firmware/.clang-tidy` covering `bugprone-*`, `cert-*`, `clang-analyzer-*`, `misc-no-recursion`, `misc-redundant-expression`, and readability brace/control-flow checks.

---

## 2. Memory & Allocation Rules

1. **Zero Dynamic Allocation [REQUIRED]** *(MISRA C:2023 Rule 21.3; NASA Power of 10 Rule 3)*:
   - Never call `malloc`, `calloc`, `realloc`, `free`, `alloca`, or `strdup`.
   - Poison heap symbols in `xz_types.h` (`#pragma GCC poison malloc calloc realloc free alloca`).
2. **Bounded Static Buffers & Compile-Time Sizing [REQUIRED]**:
   - All buffers, queues, and state contexts are statically allocated with named capacities.
   - Verify wire sizes and power-of-two ring capacities with C11 `_Static_assert`.
3. **Explicit Fixed-Width Types [REQUIRED]** *(BARR-C:2018 Rule 5.2; MISRA C:2023 Dir 4.6)*:
   - Use `<stdint.h>` (`uint8_t`, `int16_t`, `uint32_t`, `int32_t`, `int64_t`), `<stdbool.h>`, and `size_t`.
   - Use `char` only for ASCII strings. Avoid bare `int`/`short`/`long`/`unsigned` in headers and module APIs.
4. **No VLAs & No Recursion [REQUIRED]** *(MISRA C:2023 Rules 17.2, 18.8; NASA Rule 1)*:
   - Enforced via `-Wvla` and `clang-tidy` `misc-no-recursion`.
5. **Stack Discipline [REQUIRED]**:
   - Keep stack frames `<= 1024` bytes (`-Wstack-usage=1024`). Large buffers must be `static` or inside caller-owned context structs.

---

## 3. Control Flow & State Machine Rules

1. **Explicit Finite-State Machines [REQUIRED]**:
   - Multi-step workflows (homing, pick-and-place, PLC interlock, vacuum dwell, fault recovery) use explicit `enum`-typed FSMs driven by a periodic `xz_<mod>_step()` function with a dedicated transition helper resetting per-state timers.
2. **Exhaustive `switch` with Fail-Safe `default` [REQUIRED]** *(MISRA C:2023 Rule 16.4)*:
   - Every `switch` over an `enum` handles every enumerator (`-Wswitch-enum`) AND includes a `default:` branch that latches a fault and forces safe outputs.
3. **Bounded Loops Only [REQUIRED]** *(NASA Power of 10 Rule 2)*:
   - Every loop has a provable iteration cap or unsigned wrap-safe monotonic timeout (`(uint32_t)(now_us - start_us) >= timeout_us`). No unbounded hardware polling loops.
4. **Structured Control Flow [REQUIRED]** *(MISRA C:2023 Rules 15.1, 15.6; BARR-C Rule 1.3.a)*:
   - Braces `{}` on all `if`/`else`/`for`/`while` bodies. No `goto`, `setjmp`, `longjmp`.
5. **Pure Logic / HAL Separation [REQUIRED]**:
   - Core modules (`xz_types`, `xz_config`, `xz_safety_io`, `xz_kinematics`, `xz_protocol`, `xz_watchdog`, `xz_sequencer`) MUST NOT `#include "stm32h7xx_hal.h"` or CMSIS headers; hardware access is isolated to `xz_board.c` via narrow interfaces.

---

## 4. Concurrency, ISR & Cortex-M7 Rules

1. **`volatile` Discipline [REQUIRED]**: Use `volatile` strictly for MMIO registers and ISR-shared scalars; never assume atomicity for 64-bit (`int64_t`) or multi-field structs.
2. **Deterministic ISR ↔ Main-Loop Handoff [REQUIRED]**:
   - Use saved/restored `PRIMASK` critical sections (`<= 2 us`, never bare `__disable_irq()`/`__enable_irq()`) or seqlocks for multi-field/64-bit snapshots (e.g. AS5600 `int64_t total_counts`).
   - Use atomic `GPIOx->BSRR` writes from ISRs and fault handlers (never RMW `ODR`).
3. **Cortex-M7 Memory Barriers [REQUIRED]** *(ARM AN321)*:
   - `__DMB()` between shared data and publication index/flag; `__DSB()` after clearing peripheral IRQ flags before ISR exit.
4. **STM32H723 DMA & Cache Safety [REQUIRED]** *(ST AN4839)*:
   - Never place DMA buffers in `DTCMRAM` (`0x20000000`). Use `RAM_D1`/`RAM_D2` or FIFO-mode USB (`CFG_TUD_DWC2_DMA_ENABLE=0`).

---

## 5. Hardware Fail-Safe & Defensive Invariants

1. **Default-Safe Boot, Reset & Fault States [REQUIRED]**:
   - Boot and every fault path immediately force via atomic `BSRR`: all 3 TMC2240 `ENN` pins **HIGH** (disabled), `STEP0/1/2` **LOW**, Vacuum (`FAN1`/`PE5`) **LOW** (de-energized), and OMRON PLC Ready (`FAN0`/`PA8`) **LOW** (hold conveyor).
   - Faults latch until explicit clear AND hardware/interlock health checks pass.
2. **Watchdog (IWDG) Feeding Discipline [REQUIRED]**:
   - Kick `IWDG1` exclusively from the main superloop, gated on a liveness bitmask proving all periodic subsystems ran within deadline. Never kick in ISRs.
3. **CRC-Before-Mutation & Input Validation [REQUIRED]**:
   - Validate 18-byte `VisionSystem` frame length, tail, CRC-16/CCITT, `command_type`, `class_id <= 2`, `angle_01deg < 3600`, and `corr_01deg in [-1800, 1800]` **before** mutating state.
   - Enforce inter-byte frame timeout so truncated frames cannot wedge the parser.
4. **No Ignored Return Values [REQUIRED]** *(MISRA C:2023 Rule 17.7; NASA Rule 7)*:
   - Mark fallible functions `XZ_NODISCARD` (`__attribute__((warn_unused_result))`) returning `xz_err_t`.

---

## 6. Naming & Header Hygiene

- Prefix public files, functions, types, and macros with `xz_` / `XZ_`.
- Encode physical units in identifiers (`_01mm`, `_01deg`, `_us`, `_ms`, `_steps`, `_hz`).
- Include `"xz_<mod>.h"` first in `xz_<mod>.c`; use `static` for all internal symbols; use `const` for all read-only pointers and tables; no magic numbers.
