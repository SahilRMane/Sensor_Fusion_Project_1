"""fp-list-cameras: the stable paths of the connected cameras, to fill in config/cameras.yaml."""

import shutil
import subprocess
from pathlib import Path


def card_name(device: Path) -> str:
    if not shutil.which("v4l2-ctl"):
        return "?"
    info = subprocess.run(["v4l2-ctl", "-d", str(device), "--info"], capture_output=True, text=True).stdout
    for line in info.splitlines():
        if "Card type" in line:
            return line.split(":", 1)[1].strip()
    return "?"


def main() -> None:
    for folder in ("by-id", "by-path"):
        print(f"/dev/v4l/{folder}:")
        for device in sorted(Path(f"/dev/v4l/{folder}").glob("*-video-index0")):
            print(f"  {device}  ({card_name(device)})")
    try:
        import pyrealsense2 as rs
    except ImportError:
        print("RealSense: pyrealsense2 not installed")
        return
    devices = rs.context().query_devices()
    print("RealSense:" if len(devices) else "RealSense: none connected")
    for dev in devices:
        info = rs.camera_info
        print(f"  serial {dev.get_info(info.serial_number)}  ({dev.get_info(info.name)}, USB {dev.get_info(info.usb_type_descriptor)})")
