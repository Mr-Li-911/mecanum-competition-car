"""Run offline host tests only. No device, account or radio access."""
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT / "firmware/f407_4motor"
SUITES = {
    "vision": ("task_code", "competition", "k230"),
    "imu_mount": ("imu_mount",),
    "motion_nav": ("motion", "nav", "profile", "trial"),
    "stepper": ("stepper",),
    "servo": ("servo",),
}
DEFINES = """BOARD_CONFIG_H ENCODER_CPR=1320 SPEED_PERIOD_MS=50
K230_UART_BAUD=115200 BOARD_UART_BAUD=115200 UART_SEL_USART1=1
UART_SEL_USART2=2 UART_SEL_UART4=4 ZDT_UART_SEL=4 CONSOLE_UART_SEL=1 FIELD_TEST_BOOT=1""".split()


def run_c_tests():
    path = FW / "build/host"
    path.mkdir(parents=True, exist_ok=True)
    for suite, sources in SUITES.items():
        binary = path / (suite + (".exe" if os.name == "nt" else ""))
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Isrc",
                        *["-D" + d for d in DEFINES], f"tests/{suite}_test.c",
                        *[f"src/{s}.c" for s in sources], "-lm", "-o", binary],
                       cwd=FW, check=True)
        subprocess.run([binary], cwd=FW, check=True)


if __name__ == "__main__":
    run_c_tests()
    for test in ["tools/test_field.py", "tools/test_field_trial.py",
                 "tools/test_gimbal_ramp.py",
                 "esp32/qr_bridge/tests/qr_test.py"]:
        subprocess.run([sys.executable, "-B", test], cwd=ROOT, check=True)
