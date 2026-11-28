<#
.SYNOPSIS
Build the STM32 project and flash the resulting firmware with J-Link.

.PARAMETER Configuration
CMake preset and build configuration. Defaults to Release.

.PARAMETER JLinkPath
Optional path or command name for JLink.exe.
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

    Write-Host "[1/4] Configuring $Configuration..." -ForegroundColor Cyan
    Invoke-CheckedCommand -FilePath 'cmake' `
        -Arguments @('--preset', $Configuration)

    Write-Host "[2/4] Building $Configuration..." -ForegroundColor Cyan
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
