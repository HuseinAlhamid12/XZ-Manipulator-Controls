# XZ-Manipulator-Controls

**Integrasi Computer Vision dan Sistem Sortasi Konveyor untuk Pengendalian Kualitas (*Quality Control*) Komponen Kapasitor Berdasarkan Polaritas.**

Undergraduate Thesis Engineering Repository (*Tugas Akhir - Teknik Elektro / Sistem Komputer*).

---

## 1. System Overview

This repository contains software, firmware, hardware design, and test documentation for an automated capacitor inspection and sorting prototype:
1. **Perception & Quality Control:** Real-time overhead computer vision pipeline (YOLO + `minAreaRect` continuous angle calculation with PCA-moment fallback) detecting capacitor polarity orientation and spatial coordinates on a moving conveyor belt.
2. **Motion & Actuation:** 2-Axis ($XZ$) Cartesian manipulator firmware (with provisioned $\theta$ driver slot) for **STM32H723ZET6** on a **BIGTREETECH SKR Octopus Pro V1.1** board, TMC2240 SPI stepper drivers, and AS5600 12-bit magnetic encoders. The default firmware profile (`motion_diagnostics`) builds as a cooperative diagnostic executor with `MOTION_DIAG_BOUNDS_CONFIRMED=ON` and `SAFE_Z=0` / `PICK_DEPTH=0` dry-run defaults; vacuum and servo actuation and physical hardware qualification are not complete.
3. **Conveyor & Material Handling:** Industrial conveyor workstation interlocked via an OMRON PLC running custom ladder logic.

```mermaid
flowchart LR
    A[Overhead Camera] --> B[Vision System<br/>Python + YOLO]
    B -->|Framed UART 115200<br/>CRC16-CCITT| C[Motion Controller<br/>STM32H723ZET6 SKR Octopus Pro V1.1]
    C -->|SPI1 / Step-Dir| D[TMC2240 Drivers<br/>NEMA 17 Steppers]
    C -->|I2C1 / I2C4| E[AS5600 Encoders<br/>Position Feedback]
    C -. not active in diagnostic profile .-> F[Vacuum Gripper &<br/>Orientation Servo]
    G[Conveyor Belt] <-->|Sensors & Interlocks| H[OMRON PLC<br/>Ladder Logic]
    H -. intended interlock .-> C
```

---

## 2. Documentation Architecture

All core engineering specifications, protocols, wiring diagrams, and test guides are structured in [`docs/`](docs/):

```text
docs/
├── architecture/
│   ├── system_overview.md            # Block diagrams, development roadmap, diagnostics & visualization goals
│   ├── communication_protocol.md     # 18-byte Host->STM32 UART frame & CRC16-CCITT specification
│   └── motion_diagnostics_design.md  # Dual-axis STM32->Host binary records, state machine & metrology
├── hardware/
│   ├── wiring.md                     # SKR Octopus Pro V1.1, TMC2240, AS5600 & sensor wiring
│   ├── bom_and_mechanics.md          # Bill of Materials, XZ gantry mechanics, and pneumatic specs
│   ├── diagnostics_datasheet_notes.md # Verified AS5600 & TMC2240 datasheet reference and open questions
│   └── Datasheets/                   # Bundled official vendor PDFs (TMC2240 Rev 2, AS5600 v1-06)
└── testing/
    ├── README.md                     # Automated test suites & bench verification index
    ├── test_methodology.md           # V-model testing hierarchy & automated verification commands
    ├── records/                      # Empirical Stage 1/2 bring-up logs, Rerun `.rrd`, and AS5600 3-stage studies
    └── Perencanaan_Test_Realcase_XZ_Manipulator_Lengkap.xlsx
```

---

## 3. Subsystems & Directory Layout

```text
XZ-Manipulator-Controls/
├── docs/                  # Architecture, wire contracts, hardware wiring/notes & testing guides
├── Hardware/              # BTT Octopus Pro V1.1 submodule
├── MotorControls/         # Embedded STM32 firmware profiles, C drivers, emulation & CLI tools
├── packages/              # Shared Python libraries (motion_diagnostics framing, CSV & metrics)
├── Program_Ladder/        # OMRON PLC conveyor ladder logic (CX-Programmer)
├── legacy/                # Archived legacy NUCLEO-STM32F446RE hardware & firmware artifacts
└── VisionSystem/          # Host PC Python / YOLO computer vision & UART telemetry pipeline
```

| Subsystem / Directory | Primary Role | Documentation |
| :--- | :--- | :--- |
| **[`Hardware/BIGTREETECH-OCTOPUS-Pro/`](Hardware/BIGTREETECH-OCTOPUS-Pro/)** | Official BTT Octopus Pro V1.1 schematics, pinouts & hardware manual (git submodule) | [`docs/hardware/wiring.md`](docs/hardware/wiring.md) |
| **[`legacy/`](legacy/README.md)** | Archived `NUCLEO-F446RE` schematics/PCB (`XZ-Controller`), datasheets, and F446 TMC2240 examples | [`legacy/README.md`](legacy/README.md) |
| **[`MotorControls/`](MotorControls/)** | Embedded STM32 subsystem (multi-profile H723 firmware, drivers, emulation & host CLI) | [`MotorControls/README.md`](MotorControls/README.md) |
| ├── **[`MotionFirmware/`](MotorControls/MotionFirmware/)** | STM32H723ZET6 CMake/Ninja suite (`motion_diagnostics`, `stallguard_cli`, `z_bounce_emulation`, `usb_cdc`, `motion_characterization`, `as5600_tuner`), flash/DFU scripts & BTT bootloader (`tools/btt_bootloader/`) | [`MotionFirmware/README.md`](MotorControls/MotionFirmware/README.md), [`Apps/usb_cdc/README.md`](MotorControls/MotionFirmware/Apps/usb_cdc/README.md) |
| ├── **[`MotionFirmware/tools/diag/`](MotorControls/MotionFirmware/tools/diag/)** | Host Python bench CLI (`motion-diag`) for capture, sequences, heartbeats & reports | [`tools/diag/README.md`](MotorControls/MotionFirmware/tools/diag/README.md) |
| ├── **[`Drivers/`](MotorControls/Drivers/)** | Modular, host-tested C drivers for TMC2240 (SPI), AS5600 (I2C), and TinyUSB (`USB_OTG_HS`) | [`AS5600/README.md`](MotorControls/Drivers/AS5600/README.md), [`TMC2240-Driver/README.md`](MotorControls/Drivers/TMC2240-Driver/README.md) |
| ├── **[`matlab/`](MotorControls/matlab/)** | MATLAB/Simulink workspace for plant modeling, AS5600 noise analysis & thesis plots | [`matlab/README.md`](MotorControls/matlab/README.md) |
| ├── **[`Emulation/`](MotorControls/Emulation/)** | Python `MockFirmwareServer` for offline STM32H723 `VisionUart` TCP protocol testing | [`Emulation/README.md`](MotorControls/Emulation/README.md) |
| └── **[`tests/emulation/`](MotorControls/tests/emulation/)** | Automated STM32 UART protocol verification test suite | [`run_tests.py`](MotorControls/tests/emulation/run_tests.py) |
| **[`packages/motion_diagnostics/`](packages/motion_diagnostics/)** | Shared Python wire decoder, CRC16, correlation registry, long-form CSV & metrology | [`packages/motion_diagnostics/README.md`](packages/motion_diagnostics/README.md), [`motion_diagnostics_design.md`](docs/architecture/motion_diagnostics_design.md) |
| **[`VisionSystem/`](VisionSystem/)** | YOLO capacitor detection, PCA continuous angle calculation & conveyor tracking | [`VisionSystem/README.md`](VisionSystem/README.md) |
| **[`Program_Ladder/`](Program_Ladder/)** | OMRON PLC conveyor control ladder logic (CX-Programmer `.cxp`) | [`Program_Ladder/README.md`](Program_Ladder/README.md) |

---

## 4. Quick Start Guide

### Prerequisites & Dependencies

You only need the toolchain for the subsystem(s) you plan to run. All Python projects use [`uv`](https://github.com/astral-sh/uv) and target **Python 3.10+** (examples use **Python 3.12**).

| Subsystem | Required Tools & Packages | Optional / Hardware-Only Dependencies |
| :--- | :--- | :--- |
| **All (Repo Checkout)** | `git` (with submodule support for `Hardware/BIGTREETECH-OCTOPUS-Pro` and `Hardware/BIGTREETECH-Stepper-Motor-Driver`) | — |
| **Vision System (`VisionSystem/`)** | `uv`, Python `>=3.10`. Declared in `VisionSystem/pyproject.toml`: `motion-diagnostics` (local editable), `numpy`, `opencv-python`, `pyserial`; dev group: `pytest>=8`, `ruff` | `ultralytics` (YOLO inference — installed separately via `uv pip install`), trained weights at `VisionSystem/03_Models/best.pt`, dataset at `VisionSystem/02_Dataset/` (offline eval), USB webcam & USB-UART adapter (`COMx`) |
| **Host Bench CLI (`MotorControls/MotionFirmware/tools/diag/`)** | `uv`, Python `>=3.10`. Declared in `tools/diag/pyproject.toml`: `motion-diagnostics` (local editable), `pyserial>=3.5`; dev group: `pytest>=8`, `ruff` | `rerun-sdk` (optional, for viewing `.rrd` timeline captures in `docs/testing/records/`), STM32H723 over USB-C CDC or `USART2` |
| **Shared Wire/Metrology Package (`packages/motion_diagnostics/`)** | `uv`, Python `>=3.10` (pure Python stdlib runtime; `hatchling` build backend; dev group: `pytest>=8`, `ruff`) | — |
| **STM32H723 Firmware Build (`MotorControls/MotionFirmware/`)** | **CMake `>=3.22`**, **Ninja**, **Arm GNU Toolchain** (`arm-none-eabi-gcc`, `arm-none-eabi-objcopy`, `arm-none-eabi-size`), plus **network + `git`** on first configure (`ENABLE_SCRUTINY=ON` by default fetches `scrutiny-embedded` `v0.7.2` via `FetchContent`; pass `-DENABLE_SCRUTINY=OFF` for offline builds) | `sccache` (optional compiler cache), **SEGGER J-Link** (`JLink.exe` for `flash.cmd` SWD flashing & `JLinkRTTViewer.exe` for RTT logs), or **STM32CubeProgrammer** (`STM32_Programmer_CLI.exe` for `flash_dfu.cmd` USB-C DFU) |
| **Host C Unit Tests (`AS5600`, `TMC2240-Driver`, `motion_diagnostics`)** | **CMake `>=3.22`**, **Ninja**, host C11 compiler (`clang` or `gcc`), `ctest`, plus `arm-none-eabi-gcc` for the Cortex-M7 compile pass in `run_tests.ps1` | — |
| **AS5600 Tuner (`as5600_tuner`)** | Same as STM32H723 Firmware Build (`ENABLE_SCRUTINY=ON`) | `scrutiny` CLI + `arm-none-eabi-c++filt` on `PATH` (for post-build `.sfd` generation & Scrutiny server/GUI), `rtt-bridge` (optional J-Link RTT-to-UDP bridge) |
| **MATLAB Analysis (`MotorControls/matlab/`)** | MATLAB (R2023a+ recommended; Signal Processing Toolbox for FFT/PSD noise analysis) | Simulink (for closed-loop plant models) |
| **Conveyor PLC (`Program_Ladder/`)** | **OMRON CX-Programmer** (`CX-One`, v9.x+) to open `TUGAS_AKHIR_CX.cxp` | OMRON CP1E / CP2E PLC + USB/RS-232C Host Link cable |
| **ESP32 Legacy Serial Bridge (`VisionSystem/.../firmware_esp32/`)** | Arduino IDE / `arduino-cli` with ESP32 board package + `ESP32Servo` library | ESP32 DevKit (legacy bridge only; primary target is STM32H723) |

---

### Step 0: Clone Repository & Initialize Submodules

```powershell
git clone --recurse-submodules https://github.com/MorisSintong/XZ-Manipulator-Controls.git
cd XZ-Manipulator-Controls

# If already cloned without submodules:
git submodule update --init --recursive
```

---

### A. Vision System (Host PC)

Run from the repository root:

```powershell
# 1. Create venv and sync declared dependencies (numpy, opencv-python, pyserial, local motion-diagnostics, pytest, ruff)
uv sync --project VisionSystem --python 3.12

# 2. Verify offline math, CRC16 framing, tracker debounce, launcher portability & transport tests (no camera/YOLO/hardware needed)
uv run --project VisionSystem python VisionSystem\tests\verify_vision_system.py
uv run --project VisionSystem pytest VisionSystem\tests

# 3. (For live camera / image / video YOLO inference) Install Ultralytics into the VisionSystem venv
uv pip install --python VisionSystem\.venv\Scripts\python.exe ultralytics
# Ensure trained YOLO weights exist at: VisionSystem\03_Models\best.pt

# 4. Run real-time detection & 18-byte binary UART telemetry stream
uv run --project VisionSystem python VisionSystem\04_Source_Code\4_detect_realtime.py --uart-port COM9
# Or run offline on a video file without hardware:
uv run --project VisionSystem python VisionSystem\04_Source_Code\6_test_video.py --video path\to\video.mp4 --no-uart
```

---

### B. Host Bench Diagnostics & Characterization CLI (`motion-diag` / `motion-characterize`)

Used for live STM32H723 homing, move diagnostics, encoder noise capture, and motor characterization over UART/USB-CDC:

```powershell
# 1. Sync the host CLI environment (installs motion-diag, motion-characterize, pyserial, local motion-diagnostics)
uv sync --project MotorControls\MotionFirmware\tools\diag --python 3.12

# 2. Run unit tests for the shared wire library and host CLI (no hardware required)
uv run --project packages\motion_diagnostics pytest packages\motion_diagnostics\tests
uv run --project MotorControls\MotionFirmware\tools\diag pytest MotorControls\MotionFirmware\tools\diag\tests

# 3. Inspect available CLI commands
uv run --project MotorControls\MotionFirmware\tools\diag motion-diag --help
uv run --project MotorControls\MotionFirmware\tools\diag motion-characterize --help
```

---

### C. Motion Firmware, C Drivers & Emulation (STM32H723ZET6 / SKR Octopus Pro V1.1)

Ensure `cmake`, `ninja`, `arm-none-eabi-gcc`, and a host C compiler (`clang` or `gcc`) are on `PATH`:

```powershell
# 1. Build STM32H723 firmware profiles (default Debug preset builds MotionFirmware.* = motion_diagnostics)
Push-Location MotorControls\MotionFirmware
cmake --preset Debug          # Add -DENABLE_SCRUTINY=OFF for offline builds
cmake --build --preset Debug
# Optional: build a specific profile directly (e.g. stallguard_cli, motion_characterization, as5600_tuner)
# cmake --build --preset Debug --target MotionFirmware_Characterization
Pop-Location

# 2. Run host CTest + Cortex-M7 compile check for motion_diagnostics
# (Pass -HostCompiler clang if using LLVM-MinGW instead of gcc)
.\MotorControls\MotionFirmware\Apps\motion_diagnostics\Tests\run_tests.ps1 -HostCompiler clang

# 3. Run host C unit tests for AS5600 and TMC2240 drivers
cmake -S MotorControls\Drivers\AS5600 -B MotorControls\Drivers\AS5600\build-host -G Ninja -DCMAKE_C_COMPILER=clang -DAS5600_BUILD_TESTS=ON
cmake --build MotorControls\Drivers\AS5600\build-host
ctest --test-dir MotorControls\Drivers\AS5600\build-host --output-on-failure

cmake -S MotorControls\Drivers\TMC2240-Driver\Tests -B MotorControls\Drivers\TMC2240-Driver\Tests\build-host -G Ninja -DCMAKE_C_COMPILER=clang
cmake --build MotorControls\Drivers\TMC2240-Driver\Tests\build-host
ctest --test-dir MotorControls\Drivers\TMC2240-Driver\Tests\build-host --output-on-failure

# 4. Run STM32H723 mock UART protocol test suite (no hardware required)
uv run --project VisionSystem python MotorControls\tests\emulation\run_tests.py

# 5. Flash to SKR Octopus Pro V1.1
#    SWD via SEGGER J-Link (requires C:\tools\jlink\JLink.exe):
#    Profiles: diagnostics | stallguard | zbounce | usb_cdc | characterization | as5600_tuner
Push-Location MotorControls\MotionFirmware
.\flash.cmd diagnostics
#    Or USB-C DFU (requires STM32CubeProgrammer CLI + BOOT0 jumper fitted):
#    .\flash_dfu.cmd
Pop-Location
```

---
## 5. Developer & AI Assistant Guidelines

- **Vision Remediation Baseline & Guardrails:** Contributors working on the vision pipeline or STM32 integration must preserve the completed remediation baseline and verification contracts in [`VisionSystem/REMEDIATION_PLAN_AI.md`](VisionSystem/REMEDIATION_PLAN_AI.md).
- **Environment & Toolchains:** System setup guidelines, compiler paths, and developer preferences are detailed in [`AGENTS.md`](AGENTS.md) and [`CLAUDE.md`](CLAUDE.md).
