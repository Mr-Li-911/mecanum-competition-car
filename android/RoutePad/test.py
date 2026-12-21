"""Offline JVM tests. Requires JDK 17, no phone or Android SDK."""
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

root = Path(__file__).resolve().parent
out = root / "build"
out.mkdir(exist_ok=True)
with TemporaryDirectory(dir=out) as work:
    subprocess.run(["javac", "--release", "8", "-encoding", "UTF-8", "-d", work,
                    "src/Protocol.java", "src/Survey.java", "src/RunFiles.java",
                    "tests/SurveyTest.java"], cwd=root, check=True)
    subprocess.run(["java", "-ea", "-cp", work, "org.mecanum.routepad.SurveyTest"],
                   cwd=root, check=True)
