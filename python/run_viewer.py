"""Build the native SIL and launch the viewer from a source checkout."""
import os
from pathlib import Path
import shutil
import subprocess

from esp_drone_sil.viewer import main

ROOT = Path(__file__).resolve().parents[1]


def build():
    env = os.environ.copy()
    options = []
    if os.name == "nt":
        # Visual Studio Build Tools can ship CMake and Ninja outside PATH.
        vswhere = Path(os.environ.get("ProgramFiles(x86)", "")) / "Microsoft Visual Studio/Installer/vswhere.exe"
        if vswhere.is_file():
            install = subprocess.check_output([
                vswhere, "-latest", "-products", "*", "-requires",
                "Microsoft.VisualStudio.Component.VC.CMake.Project", "-property", "installationPath",
            ], text=True).strip()
            if install:
                tools = Path(install) / "Common7/IDE/CommonExtensions/Microsoft/CMake"
                env["PATH"] += f";{tools / 'CMake/bin'};{tools / 'Ninja'}"
        options = ["-G", "Ninja", "-DCMAKE_C_COMPILER=gcc", "-DCMAKE_CXX_COMPILER=g++"]

    cmake = shutil.which("cmake", path=env["PATH"])
    if not cmake:
        raise SystemExit("CMake not found. See Readme.md for build prerequisites.")
    subprocess.run([cmake, "-S", ".", "-B", "build-viewer", "-DCMAKE_BUILD_TYPE=RelWithDebInfo",
                    *options], cwd=ROOT, env=env, check=True)
    subprocess.run([cmake, "--build", "build-viewer", "--parallel"], cwd=ROOT, env=env, check=True)


if __name__ == "__main__":
    build()
    main()
