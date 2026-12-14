# STM32 3CH FD-CAN Logger

## Project shape

- Target MCU: STM32G474RETx, Cortex-M4, hard-float ABI.
- The firmware uses STM32 HAL and CubeMX-generated initialization for three FDCAN peripherals, LPUART1, I2C2, SPI2, DMA, GPIO, and interrupts.
- Application entry and generated startup code are under `Core/` and the repository root. HAL and CMSIS sources live under `Drivers/`.
- The `.ioc` file is the source of truth for peripheral, pin, clock, and DMA configuration.

## Build and validation

- Use the CMake presets from the repository root: `cmake --preset Debug` and `cmake --build --preset Debug`.
- Use `cmake --preset Release` and `cmake --build --preset Release` for release validation.
- The toolchain is `cmake/gcc-arm-none-eabi.cmake`; `arm-none-eabi-gcc`, CMake, and Ninja must be available on `PATH`.
- The build produces `STM32_3CH_FD-CAN_Logger.elf` and a linker map file. Review the linker memory-usage output for embedded changes.
- There are no host-side unit tests configured. For firmware behavior, validate by compiling the affected preset and, when hardware is available, exercising the relevant peripheral and interrupt path.

## Generated-code boundaries

- Treat `STM32_3CH_FD-CAN_Logger.ioc`, `Core/Src` CubeMX initialization files, `Core/Inc` generated headers, `startup_stm32g474xx.s`, the linker script, and `cmake/stm32cubemx/CMakeLists.txt` as generated or hardware-contract files.
- Do not edit STM32 HAL/CMSIS files under `Drivers/`.
- Preserve CubeMX `USER CODE BEGIN` / `USER CODE END` regions when a generated file must be changed. Prefer new application modules over expanding `main.c` or generated interrupt/MSP files.
- Put application headers in `Core/Inc` and application sources in `Core/Src`. Add new source files to the user-maintained root `CMakeLists.txt`; do not rely on manual edits to generated build files.
- If a peripheral, pin, clock, DMA channel, or interrupt mapping changes, update the `.ioc` configuration and regenerate with CubeMX, then rebuild. Re-check generated files afterward because regeneration can overwrite generated CMake content.

## Embedded coding rules

- Use C11-compatible C and the existing STM32 HAL conventions. Keep public interfaces in headers and include only what each module needs.
- Treat interrupt handlers and DMA callbacks as latency-sensitive: do not block, allocate, or perform lengthy formatting there. Defer work to the main loop or an application service.
- Make shared state between interrupt/DMA context and foreground code explicit, using `volatile` where appropriate and documenting ownership and concurrency assumptions.
- For ring buffers, state capacity, element size, producer/consumer ownership, and overflow policy in the API. Power-of-two capacities may use bit masking, but validate configuration at compile time when required.
- Check HAL return values and route unrecoverable initialization failures through the existing `Error_Handler()` path.
- Keep UART logging and DMA transfers non-blocking. Preserve buffer lifetime until DMA completion and handle transfer-complete/error callbacks consistently.

## Change workflow

1. Identify whether the owning file is generated or application-owned before editing.
2. Make the smallest change in an application module or a preserved user-code region.
3. Build the affected preset, then build both `Debug` and `Release` when changing shared code, CMake, linker settings, or generated configuration.
4. Report hardware-only validation separately from compile-time validation; do not claim a peripheral works without hardware evidence.
5. After implementation and validation pass, commit changes directly to the currently checked-out branch by default. Do not switch branches or open a pull request unless requested.

## Useful files

- [CMakeLists.txt](CMakeLists.txt) - user-maintained target and application source registration.
- [CMakePresets.json](CMakePresets.json) - Debug and Release configure/build presets.
- [STM32_3CH_FD-CAN_Logger.ioc](STM32_3CH_FD-CAN_Logger.ioc) - CubeMX peripheral and pin configuration.
- [Core/Src/main.c](Core/Src/main.c) - generated startup sequence and main loop extension points.
- [Core/Src/stm32g4xx_it.c](Core/Src/stm32g4xx_it.c) - generated interrupt forwarding.
- [cmake/stm32cubemx/CMakeLists.txt](cmake/stm32cubemx/CMakeLists.txt) - generated source and HAL composition; avoid hand-maintained application changes here.
