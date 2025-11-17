#Just a helper script to ensure required packages are installed.

import sys
import subprocess
import importlib

# Tên package trên pip
REQUIRED_PACKAGES = [
    "pyqt5",
    "matplotlib",
    "rplidar"
]

def ensure_package(pkg_name: str, import_name: str | None = None):
    """
    pkg_name: package name used for pip (pip install pkg_name)
    import_name: module name used for import; if None, use pkg_name
    """
    if import_name is None:
        import_name = pkg_name

    try:
        importlib.import_module(import_name)
        print(f"[ensure_deps] OK: {import_name} is already installed.")
    except ImportError:
        print(f"[ensure_deps] Missing {pkg_name}, installing...")
        subprocess.check_call([sys.executable, "-m", "pip", "install", pkg_name])
        print(f"[ensure_deps] Installed {pkg_name}.")
def ensure_all():
    ensure_package("pyqt5", "PyQt5")
    ensure_package("matplotlib")
    ensure_package("rplidar")

if __name__ == "__main__":
    ensure_all()
