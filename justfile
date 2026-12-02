set windows-shell := ["pwsh.exe", "-NoLogo", "-NoProfile", "-Command"]

fw_dir := "MotorControls/MotionFirmware"
diag_dir := "MotorControls/MotionFirmware/tools/diag"
mc_tests := "MotorControls/MotionFirmware/Apps/motion_characterization/tests"
mc_build := "MotorControls/MotionFirmware/build/host-characterization"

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

# Configure and run motion_characterization C host unit tests
test-host:
    cmake -S {{mc_tests}} -B {{mc_build}} -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build {{mc_build}}
    ctest --test-dir {{mc_build}} --output-on-failure

# Refresh all compile_commands.json databases for clangd
lsp-refresh: (fw-configure "Debug")
    cmake -S {{mc_tests}} -B {{mc_build}} -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# Run clangd diagnostic check on a single C/C++ file
clangd-check file:
    clangd --clang-tidy --query-driver="**/*arm-none-eabi*" --check={{file}}

# Run full verification (Python static checks + all Python tests + C host tests)
verify: check test-py test-host
