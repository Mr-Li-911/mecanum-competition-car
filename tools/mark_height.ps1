param(
    [int]$Height = 27484,
    [string]$Ocd = 'E:\single computer\stm32\tools\xpack-openocd-0.12.0-7\bin\openocd.exe',
    [string]$Gdb = 'E:\single computer\stm32\tools\xpack-arm-none-eabi-gcc-15.2.1-1.1\bin\arm-none-eabi-gdb.exe',
    [string]$Elf = "$PSScriptRoot\..\firmware\f407_4motor\build\f407_4motor.elf"
)
# Re-mark the screw camera height over SWD: no console, no Bluetooth.
# The drive position is absolute and the record lives in STM32 Flash, so one
# call into the firmware is enough. The X42S must be powered, idle and fault free.
$ErrorActionPreference = 'Stop'
$Elf = (Resolve-Path $Elf).Path
$scratch = Join-Path $env:TEMP 'car_mark_height'
New-Item -ItemType Directory -Force $scratch | Out-Null

$listening = $false
try { $listening = (Test-NetConnection 127.0.0.1 -Port 3333 -InformationLevel Quiet -WarningAction SilentlyContinue) } catch { }
$ocdProcess = $null
if (-not $listening) {
    $ocdProcess = Start-Process -FilePath $Ocd -PassThru `
        -ArgumentList '-f interface/stlink.cfg -f target/stm32f4x.cfg -c init' `
        -RedirectStandardOutput (Join-Path $scratch 'ocd.out') `
        -RedirectStandardError (Join-Path $scratch 'ocd.err')
    Start-Sleep -Seconds 3
    if ($ocdProcess.HasExited) {
        Get-Content (Join-Path $scratch 'ocd.err') -Tail 6
        throw 'OpenOCD failed to start'
    }
}

function Invoke-Gdb([string[]]$body) {
    $file = Join-Path $scratch 'cmd.gdb'
    $lines = @('set pagination off', 'set confirm off', "file `"$Elf`"",
               'target extended-remote localhost:3333', 'monitor halt') + $body +
             # detach alone leaves the core halted; resume explicitly
             @('monitor resume', 'detach', 'quit')
    Set-Content -Path $file -Value $lines -Encoding ASCII
    # cmd keeps gdb's stderr warnings from turning into PowerShell errors
    & cmd.exe /c "`"$Gdb`" --batch -x `"$file`" 2>&1" |
        Where-Object { $_ -notmatch 'CP1252|bug report|hardware breakpoints|Remote target|bb_delay|__asm' }
}

try {
    '--- screw state (phase 0 = idle) ---'
    Invoke-Gdb @(
        "p (int)'stepper.c'::phase",
        "p (char *)'stepper.c'::fault",
        "p (int)'stepper.c'::position"
    )

    '--- mark camera height ---'
    $mark = (Invoke-Gdb @("p (int)stepper_mark_height($Height)")) -join "`n"
    $mark
    if ($mark -match '\$\d+ = 0\s*$') {
        'Rejected: drive is not idle (X42S unpowered or RS485 not answering). Power the car and retry.'
        return 1
    }

    Start-Sleep -Seconds 2

    '--- verify through the camera-lift path ---'
    Invoke-Gdb @('p (int)stepper_prepare_camera()')
    Start-Sleep -Seconds 1
    $verify = (Invoke-Gdb @(
        'p (int)stepper_camera_ready()',
        "p (int)'stepper.c'::position"
    )) -join "`n"
    $verify
    if ($verify -match '\$1 = 1') {
        'Camera height restored: record valid and matches the current screw position.'
        return 0
    }
    'Not ready: see fault/position above.'
    return 1
}
finally {
    if ($ocdProcess -and -not $ocdProcess.HasExited) { $ocdProcess | Stop-Process -Force }
}
