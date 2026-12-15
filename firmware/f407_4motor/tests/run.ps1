$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
    New-Item -ItemType Directory -Force 'build/host' | Out-Null
    $opts = @('-std=c11','-Wall','-Wextra','-Isrc','-DBOARD_CONFIG_H','-DMOTOR_DUTY_MAX=1000',
      '-DENCODER_CPR=1320','-DSPEED_PERIOD_MS=50','-DK230_UART_BAUD=115200',
      '-DBOARD_UART_BAUD=115200','-DUART_SEL_USART1=1','-DUART_SEL_USART2=2',
      '-DUART_SEL_UART4=4','-DZDT_UART_SEL=4','-DCONSOLE_UART_SEL=1','-DFIELD_TEST_BOOT=1')
    $suites = [ordered]@{
      vision=@('src/task_code.c','src/competition.c','src/k230.c')
      imu_mount=@('src/imu_mount.c')
      teach=@('src/teach.c')
      inertial=@('src/inertial.c')
      speed_ctrl=@('src/speed_ctrl.c')
      braking=@('src/profile.c')
      motion_nav=@('src/motion.c','src/nav.c','src/profile.c','src/trial.c')
      stepper=@('src/stepper.c')
      servo=@('src/servo.c')
    }
    foreach ($name in $suites.Keys) {
        $exe = "./build/host/$name.exe"
        & gcc @opts "tests/${name}_test.c" $suites[$name] -o $exe
        if ($LASTEXITCODE -ne 0) { throw "$name compile failed" }
        & $exe
        if ($LASTEXITCODE -ne 0) { throw "$name test failed" }
    }
} finally {
    Pop-Location
}
