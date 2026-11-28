# Build And Flash Script Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Create a PowerShell script that builds the selected CMake preset and flashes the resulting ELF with J-Link only after a successful build.

**Architecture:** The script resolves paths relative to its own location, runs CMake configure/build through a checked helper, validates the ELF, and streams a fixed SWD command sequence to J-Link Commander. Every failure produces a non-zero PowerShell exception before or during hardware access.

**Tech Stack:** PowerShell 7, CMake presets, Ninja, ARM GNU Toolchain, J-Link Commander

---

### Task 1: Create the build-and-flash script

**Files:**
- Create: `build_and_flash.ps1`

- [x] **Step 1: Add the complete script**

```powershell
<#
.SYNOPSIS
Build the STM32 project and flash the resulting ELF with J-Link.

.PARAMETER Configuration
CMake preset and build configuration. Defaults to Release.

.PARAMETER JLinkPath
Optional absolute path to JLink.exe.
#>
[CmdletBinding()]
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Configuration = 'Release',

    [string]$JLinkPath = ''
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Invoke-CheckedCommand {
    param(
        [Parameter(Mandatory = $true)]
        [string]$FilePath,

        [Parameter(Mandatory = $true)]
        [string[]]$Arguments
    )

    & $FilePath @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "'$FilePath' exited with code $LASTEXITCODE."
    }
}

function Resolve-JLinkPath {
    param([string]$RequestedPath)

    if (-not [string]::IsNullOrWhiteSpace($RequestedPath)) {
        if (Test-Path -LiteralPath $RequestedPath -PathType Leaf) {
            return (Resolve-Path -LiteralPath $RequestedPath).Path
        }

        $requestedCommand = Get-Command $RequestedPath -ErrorAction SilentlyContinue
        if ($requestedCommand) {
            return $requestedCommand.Source
        }

        throw "JLink.exe was not found at '$RequestedPath'."
    }

    $jlinkCommand = Get-Command 'JLink.exe' -ErrorAction SilentlyContinue
    if ($jlinkCommand) {
        return $jlinkCommand.Source
    }

    $defaultPath = 'C:\Program Files\SEGGER\JLink\JLink.exe'
    if (Test-Path -LiteralPath $defaultPath -PathType Leaf) {
        return $defaultPath
    }

    throw 'JLink.exe was not found. Install SEGGER J-Link or pass -JLinkPath.'
}

$projectRoot = $PSScriptRoot
$originalLocation = Get-Location

Push-Location -LiteralPath $projectRoot
try {
    if (-not (Get-Command 'cmake' -ErrorAction SilentlyContinue)) {
        throw 'cmake was not found in PATH.'
    }

    if (-not (Get-Command 'arm-none-eabi-objcopy' -ErrorAction SilentlyContinue)) {
        throw 'arm-none-eabi-objcopy was not found in PATH.'
    }

    $JLinkPath = Resolve-JLinkPath -RequestedPath $JLinkPath

    Write-Host "[1/3] Configuring $Configuration..." -ForegroundColor Cyan
    Invoke-CheckedCommand -FilePath 'cmake' `
        -Arguments @('--preset', $Configuration)

    Write-Host "[2/3] Building $Configuration..." -ForegroundColor Cyan
    Invoke-CheckedCommand -FilePath 'cmake' `
        -Arguments @('--build', '--preset', $Configuration)

    $elfPath = Join-Path $projectRoot "build\$Configuration\bigkeng.elf"
    if (-not (Test-Path -LiteralPath $elfPath -PathType Leaf)) {
        throw "Firmware ELF was not produced: $elfPath"
    }

    $hexPath = Join-Path $projectRoot "build\$Configuration\bigkeng.hex"
    Write-Host "[3/4] Generating $(Split-Path -Leaf $hexPath)..." -ForegroundColor Cyan
    Invoke-CheckedCommand -FilePath 'arm-none-eabi-objcopy' `
        -Arguments @('-O', 'ihex', $elfPath, $hexPath)

    Write-Host "[4/4] Flashing $(Split-Path -Leaf $hexPath)..." -ForegroundColor Cyan
    $jlinkCommands = @(
        'device STM32F407VE',
        'si SWD',
        'speed 4000',
        'connect',
        'halt',
        ('loadfile "{0}"' -f $hexPath),
        'reset',
        'go',
        'exit'
    )

    $jlinkCommands | & $JLinkPath -NoGui 1 -ExitOnError 1
    if ($LASTEXITCODE -ne 0) {
        throw "J-Link exited with code $LASTEXITCODE."
    }

    Write-Host "Build and flash completed: $hexPath" -ForegroundColor Green
}
finally {
    Set-Location -LiteralPath $originalLocation
}
```

### Task 2: Validate the script syntax

**Files:**
- Inspect: `build_and_flash.ps1`

- [x] **Step 1: Parse the script without running it**

Run:

```powershell
$tokens = $null
$errors = $null
[System.Management.Automation.Language.Parser]::ParseFile(
    (Resolve-Path '.\build_and_flash.ps1'),
    [ref]$tokens,
    [ref]$errors
) | Out-Null
if ($errors.Count -ne 0) { $errors | Format-List; exit 1 }
Write-Output 'PowerShell syntax OK.'
```

Expected: `PowerShell syntax OK.`

### Task 3: Build and flash the connected target

**Files:**
- Execute: `build_and_flash.ps1`
- Output: `build/Release/bigkeng.elf`

- [x] **Step 1: Run the integrated script**

Run:

```powershell
.\build_and_flash.ps1
```

Expected:

- CMake configures and builds successfully.
- J-Link connects to STM32F407 via SWD.
- J-Link loads and verifies the generated HEX file.
- The target resets and resumes.
- The script exits with code zero.
