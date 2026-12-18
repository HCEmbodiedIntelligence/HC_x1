"""Compile the production camera clock with synthetic stamps and a private record directory."""

from pathlib import Path
import subprocess


def test_camera_clock_sync(tmp_path):
    tests = Path(__file__).resolve().parent
    sources = tests.parent / "src/hc_tj/hc_tj_camera_bridge/src"
    executable = tmp_path / "camera_clock_sync"
    subprocess.run([
        "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(sources),
        str(tests / "camera_clock_sync.cpp"), "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable), str(tmp_path)], check=True, cwd=tmp_path, timeout=5)
