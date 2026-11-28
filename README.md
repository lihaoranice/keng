# keng

STM32F407 four-wheel motor control firmware.

## Hardware

- MCU: STM32F407VET6
- Motor drivers: AT8236
- Debug/flash probe: SEGGER J-Link over SWD
- Motors: A, B, C, and D with signed PWM and encoder feedback

## Build

Requirements:

- CMake
- Ninja
- Arm GNU Toolchain with `arm-none-eabi-*` tools on `PATH`
- SEGGER J-Link software for flashing

Configure and build a preset from PowerShell:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

Or use the integrated build-and-flash script:

```powershell
.\build_and_flash.ps1 -Configuration Debug
```

## Motor Mapping

| Motor | PWM timer | Encoder |
|---|---|---|
| A | TIM4 | TIM2 |
| B | TIM9 | TIM3 |
| C | TIM1 | PB6/PB7 EXTI software decoder |
| D | TIM1 | TIM5 |

The firmware initializes all motor targets to zero. Motor and encoder direction
calibration must be performed with the wheels lifted before running on the
ground.
