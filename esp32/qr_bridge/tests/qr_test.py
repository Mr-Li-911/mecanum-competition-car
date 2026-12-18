"""Host integration test. Requires OpenCV, NumPy and GCC."""
import subprocess
import tempfile
from pathlib import Path

import cv2
import numpy as np

root = Path(__file__).resolve().parents[1]
lib = root / 'components/quirc/lib'
src = root.parents[1] / 'firmware/f407_4motor/src'


def frame(text, rotate, mirror=False):
    modules = cv2.QRCodeEncoder_create().encode(text)
    gray = cv2.resize(modules, None, fx=10, fy=10, interpolation=cv2.INTER_NEAREST)
    gray = np.rot90(gray, rotate)
    if mirror:
        gray = np.fliplr(gray)
    canvas = np.full((480, 640), 255, np.uint8)
    y, x = (480-gray.shape[0])//2, (640-gray.shape[1])//2
    canvas[y:y+gray.shape[0], x:x+gray.shape[1]] = gray
    return canvas.tobytes()


with tempfile.TemporaryDirectory() as folder:
    exe = Path(folder) / 'qr_test.exe'
    subprocess.run(['gcc', '-std=c11', '-O2', '-UNDEBUG', '-I', lib, '-I', src,
                    '-I', root / 'main', root / 'tests/qr_test.c', root / 'main/qr_decode.c',
                    src / 'task_code.c', *sorted(lib.glob('*.c')), '-lm', '-o', exe], check=True)
    example = '132+231+213+132'
    frames = b''.join(frame(example, i) for i in range(4))
    frames += frame(example, 0, True) + frame('132+111+213+132', 0)
    # A dark-to-light gradient overwhelms a single global threshold.
    gray = np.frombuffer(frame(example, 0), np.uint8).reshape(480, 640)
    ramp = np.linspace(0, 185, 640, dtype=np.uint8)
    frames += (gray // 4 + ramp).tobytes()
    frames += bytes(640 * 480)
    other = np.frombuffer(frame('123+123+123+321', 0), np.uint8).reshape(480, 640)
    frames += np.minimum(np.roll(gray, -150, axis=1), np.roll(other, 150, axis=1)).tobytes()
    subprocess.run([exe], input=frames, check=True)
