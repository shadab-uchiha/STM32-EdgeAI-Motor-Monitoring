"""Run native checks from the repository root. Set HOST_SANITIZE=1 on Linux."""
import os
from pathlib import Path
import subprocess
import sys

build = Path("build/host").resolve()
build.mkdir(parents=True, exist_ok=True)
for counters in build.glob("*.gcda"):
    counters.unlink()
flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow", "-fanalyzer", "--coverage"]
if os.environ.get("HOST_SANITIZE"):
    flags += ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
flags += ["-Ifirmware", "-Wconversion"]
for sources in [['tests/test_motor_math.c'], ['tests/test_rpm_capture.c', 'firmware/rpm_capture.c']]:
    exe = build / (Path(sources[0]).stem + (".exe" if os.name == "nt" else ""))
    subprocess.run(["gcc", *flags, *sources, "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    print(exe.stem, "passed", flush=True)
os.environ["COVERAGE_DIR"] = str(build)
for suite in ['tests']:
    subprocess.run([sys.executable, "-m", "unittest", "discover", "-v", "-s", suite], check=True)
for notes in sorted(build.glob("*.gcno")):
    subprocess.run(["gcov", "-n", str(notes)], check=True)
