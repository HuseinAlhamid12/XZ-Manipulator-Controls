# Legacy NUCLEO-STM32F446RE Archive

Archived hardware, datasheet, and example artifacts from the earlier **STM32F446RE Nucleo-64 (`MB1136`)** prototype, preserved for reference. Active development targets **STM32H723ZET6 (BIGTREETECH SKR Octopus Pro V1.1)** in `MotorControls/MotionFirmware/` and `docs/hardware/wiring.md`.

| Path in `legacy/` | Former Repo Path (Removed) | Contents |
| :--- | :--- | :--- |
| `legacy/Hardware/XZ-Controller/` | `Hardware/XZ-Controller/` | Legacy KiCad 10 `NUCLEO-F446RE` schematic/PCB, symbols, footprints, STEP models, and `Optocoupler-io.kicad_sch` |
| `legacy/docs/hardware/Datasheets/STM32f446re/` | `docs/hardware/Datasheets/STM32f446re/` | `um1724`, `rm0390`, `pm0214`, and `DS_stm32f446re` PDFs |
| `legacy/docs/hardware/wiring_nucleo_f446re_legacy.md` | `docs/hardware/wiring_nucleo_f446re_legacy.md` | Historical Nucleo-64 wiring specification |
| `legacy/TMC2240-Driver/examples/` | `MotorControls/Drivers/TMC2240-Driver/examples/` | Legacy `STM32CubeIDE_Project` and `StallGuard4_Homing_Demo` for F446RE |
| `legacy/TMC2240-Driver/firmware/` | `MotorControls/Drivers/TMC2240-Driver/firmware/` | Pre-compiled F446RE diagnostic binaries (`Test-TMC2240.{elf,bin,hex}`) |
