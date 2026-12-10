set windows-shell := ["pwsh.exe", "-NoLogo", "-NoProfile", "-Command"]

fw_dir := "MotorControls/MotionFirmware"
diag_dir := "MotorControls/MotionFirmware/tools/diag"
mc_tests := "MotorControls/MotionFirmware/Apps/motion_characterization/tests"
mc_build := "MotorControls/MotionFirmware/build/host-characterization"
md_tests := "MotorControls/MotionFirmware/Apps/motion_diagnostics/Tests"
md_build := "MotorControls/MotionFirmware/build/host-diagnostics"
sg_tests := "MotorControls/MotionFirmware/Apps/stallguard_cli/tests"
sg_build := "MotorControls/MotionFirmware/build/host-stallguard"
xz_tests := "MotorControls/MotionFirmware/Apps/xz_firmware/tests"
xz_build := "MotorControls/MotionFirmware/build/host-xz"
as5600_dir := "MotorControls/Drivers/AS5600"
as5600_build := "MotorControls/MotionFirmware/build/host-as5600"
tmc_tests := "MotorControls/Drivers/TMC2240-Driver/Tests"
tmc_build := "MotorControls/MotionFirmware/build/host-tmc2240"

# List available recipes
default:
    @just --list

# Fast static checks (Python lint + type check)
check: lint typecheck

# Run ruff lint across the repo
lint:
    ruff check .

# Auto-fix safe ruff lint issues
lint-fix:
    ruff check --fix .

# Run ty type checker across the repo
typecheck:
    ty check

# Sync all Python uv environments
py-sync:
    uv sync --project VisionSystem
    uv sync --project packages/motion_diagnostics
    uv sync --project {{diag_dir}}

# Run all Python test suites (VisionSystem + motion_diagnostics + diag CLI)
test-py:
    uv run --project VisionSystem python VisionSystem/tests/verify_vision_system.py
    uv run --project VisionSystem pytest VisionSystem/tests
    uv run --project packages/motion_diagnostics pytest packages/motion_diagnostics/tests
    uv run --project {{diag_dir}} pytest {{diag_dir}}/tests

# Configure firmware CMake preset (refreshes compile_commands.json for clangd)
[working-directory('MotorControls/MotionFirmware')]
fw-configure preset="Debug" *args="":
    cmake --preset {{preset}} {{args}}

# Build firmware CMake preset
[working-directory('MotorControls/MotionFirmware')]
fw-build preset="Debug" *args="":
    cmake --build --preset {{preset}} {{args}}

# Configure and run all C host unit test suites
test-host: test-host-mc test-host-diag test-host-sg test-host-xz

# Run motion_characterization C host tests
test-host-mc:
    cmake -S {{mc_tests}} -B {{mc_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build {{mc_build}}
    ctest --test-dir {{mc_build}} --output-on-failure

# Run motion_diagnostics C host tests
test-host-diag:
    cmake -S {{md_tests}} -B {{md_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build {{md_build}}
    ctest --test-dir {{md_build}} --output-on-failure

# Run stallguard_cli C host tests
test-host-sg:
    cmake -S {{sg_tests}} -B {{sg_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build {{sg_build}}
    ctest --test-dir {{sg_build}} --output-on-failure

# Run XZ-Firmware Stage 4 C host unit tests
test-host-xz:
    cmake -S {{xz_tests}} -B {{xz_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build {{xz_build}}
    ctest --test-dir {{xz_build}} --output-on-failure

# Refresh all compile_commands.json databases for clangd
lsp-refresh: (fw-configure "Debug")
    cmake -S {{mc_tests}} -B {{mc_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake -S {{md_tests}} -B {{md_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake -S {{sg_tests}} -B {{sg_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake -S {{as5600_dir}} -B {{as5600_build}} -G Ninja -DAS5600_BUILD_TESTS=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake -S {{tmc_tests}} -B {{tmc_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake -S {{xz_tests}} -B {{xz_build}} -G Ninja -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# Run clangd diagnostic check on a single C/C++ file
clangd-check file:
    clangd --clang-tidy --query-driver="**/*arm-none-eabi*" --check={{file}}

# Run full verification (Python static checks + all Python tests + C host tests)
verify: check test-py test-host
