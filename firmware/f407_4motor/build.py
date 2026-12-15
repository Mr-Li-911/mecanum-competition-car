"""Build for STM32F407ZGT6. Never connects to a board."""
from pathlib import Path
import os
import shutil
import subprocess

ROOT = Path(__file__).resolve().parent
CPU = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
CFLAGS = CPU + [
    "-O2", "-g", "-std=gnu11", "-Wall", "-Wextra", "-Wno-unused-parameter",
    "-ffunction-sections", "-fdata-sections", "-fno-common", "-DSTM32F407xx",
    "-Isrc", "-Icmsis/device", "-Icmsis/core",
]
if os.environ.get("TRIAL_DIAG_WIDE") == "1":
    # Temporary bench diagnostic only: keep lateral/heading/link/stall guards,
    # widen translational overrun/terminal acceptance and the residual stall
    # threshold; allow a slower diagnostic heartbeat because BLE can be >450ms.
    CFLAGS += ["-DTRIAL_TRANSLATE_OVERRUN_MM=120", "-DTRIAL_TRANSLATE_DONE_MM=60",
               "-DTRIAL_TRANSLATE_STALL_MM=60", "-DTRIAL_LINK_MS=1000U"]
OUT = Path("build/f407_4motor")


def run(tool, *args):
    name = "arm-none-eabi-" + tool
    folder = os.environ.get("ARM_GCC_BIN")
    executable = shutil.which(name, path=folder)
    if not executable:
        raise SystemExit(f"Cannot find {name}. Set ARM_GCC_BIN or PATH to the Arm GNU toolchain bin directory.")
    subprocess.run([executable, *args], cwd=ROOT, check=True)


if __name__ == "__main__":
    (ROOT / "build/obj").mkdir(exist_ok=True, parents=True)
    objects = []
    sources = sorted((ROOT / "src").glob("*.c"))
    sources.append(ROOT / "cmsis/device/startup_stm32f407xx.s")
    for src in sources:
        obj = Path("build/obj") / (src.stem + ".o")
        flags = ["-x", "assembler-with-cpp"] if src.suffix == ".s" else []
        run("gcc", *CFLAGS, *flags, "-c", src.relative_to(ROOT), "-o", obj)
        objects.append(obj)
    elf = OUT.with_suffix(".elf")
    run("gcc", *objects, *CPU, "-O2", "-g", "-nostartfiles",
        "-specs=nano.specs", "-specs=nosys.specs", "-Wl,--gc-sections",
        "-Wl,--print-memory-usage", "-T", "cmsis/ld/stm32f407zgt6.ld",
        "-Wl,-Map=" + str(OUT.with_suffix(".map")), "-lm", "-o", elf)
    for fmt, ext in (("ihex", ".hex"), ("binary", ".bin")):
        run("objcopy", "-O", fmt, elf, OUT.with_suffix(ext))
    if (ROOT / OUT.with_suffix(".bin")).stat().st_size > 0xE0000:
        raise SystemExit("Application would overlap the configuration sector at 0x080E0000.")
    run("size", elf)
