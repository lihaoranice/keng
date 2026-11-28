# Build And Flash Script Design

## Goal

Provide one PowerShell command that configures, builds, and flashes the
STM32F407 project through J-Link, while stopping immediately if any stage
fails.

## Interface

Create `build_and_flash.ps1` in the project root with:

```powershell
.\build_and_flash.ps1
.\build_and_flash.ps1 -Configuration Debug
.\build_and_flash.ps1 -JLinkPath "D:\Tools\JLink\JLink.exe"
```

`-Configuration` defaults to `Release` and accepts only `Debug` or `Release`.
`-JLinkPath` is optional. When omitted, the script checks `PATH` and then the
standard SEGGER installation directory.

## Execution Flow

1. Resolve the project root from `$PSScriptRoot`.
2. Validate that CMake and J-Link are available.
3. Run `cmake --preset <Configuration>`.
4. Run `cmake --build --preset <Configuration>`.
5. Confirm `build/<Configuration>/bigkeng.elf` exists.
6. Convert the ELF to `build/<Configuration>/bigkeng.hex` with
   `arm-none-eabi-objcopy`.
7. Send J-Link Commander a command sequence that selects `STM32F407VE`, SWD at
   4 MHz, connects, halts, loads the HEX file, resets, and resumes the core.
8. Return the terminal to the original working directory.

## Failure Handling

- Stop before connecting to the target if configuration, compilation, ELF
  validation, or HEX generation fails.
- Throw a descriptive PowerShell exception on a non-zero CMake or J-Link exit
  code.
- Preserve the invoking process's working directory with `try/finally`.
- Do not create persistent J-Link command files.

## J-Link Sequence

```text
device STM32F407VE
si SWD
speed 4000
connect
halt
loadfile "<absolute path>/bigkeng.hex"
reset
go
exit
```

The commands are streamed to `JLink.exe` through standard input so no temporary
file lifecycle is required.

## Verification

- Parse-check the PowerShell script without executing it.
- Run the script with the connected board and confirm CMake succeeds.
- Confirm J-Link reports connection, download, verification, and reset.
- Confirm the process exits with code zero after the target resumes.
