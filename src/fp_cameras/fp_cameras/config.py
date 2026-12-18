"""config/cameras.yaml: the four study cameras, by stable device path, and the LeRobot string built from it.

The YAML maps each camera name to its fields:

    wrist_left: {kind: opencv, device: /dev/v4l/by-id/...-video-index0, width: 640, height: 480, fps: 30}
    scene_d435: {kind: intelrealsense, serial: "123456789", width: 640, height: 480, fps: 30, use_depth: true}
"""

import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import yaml

REQUIRED = ("wrist_left", "wrist_right", "scene_webcam", "scene_d435")
STABLE_PREFIXES = ("/dev/v4l/by-id/", "/dev/v4l/by-path/")


@dataclass(frozen=True)
class CameraConfig:
    name: str
    kind: Literal["opencv", "intelrealsense"]
    device: str | None
    serial: str | None
    width: int
    height: int
    fps: int
    use_depth: bool = False


def load_camera_config(path: Path) -> dict[str, CameraConfig]:
    raw = yaml.safe_load(Path(path).read_text()) or {}
    missing = [name for name in REQUIRED if name not in raw]
    if missing:
        raise ValueError(f"{path}: missing cameras {', '.join(missing)}")
    cams = {}
    for name, fields in raw.items():
        cam = CameraConfig(
            name=name,
            kind=fields["kind"],
            device=fields.get("device"),
            serial=None if fields.get("serial") is None else str(fields["serial"]),
            width=int(fields["width"]),
            height=int(fields["height"]),
            fps=int(fields["fps"]),
            use_depth=bool(fields.get("use_depth", False)),
        )
        if cam.kind == "opencv":
            if not cam.device or not cam.device.startswith(STABLE_PREFIXES):
                raise ValueError(
                    f"{name}: device {cam.device!r} must be a by-id or by-path path (/dev/videoN changes on replug)"
                )
        elif cam.kind == "intelrealsense":
            if not cam.serial:
                raise ValueError(f"{name}: a RealSense camera needs its serial (see fp-list-cameras)")
        else:
            raise ValueError(f"{name}: kind {cam.kind!r} is not opencv or intelrealsense")
        cams[name] = cam
    return cams


def check_against_calibration(cams: dict[str, CameraConfig], calibration_dir: Path) -> None:
    """Raise if a camera's mode differs from the one its intrinsics were calibrated at."""
    for name, cam in cams.items():
        path = Path(calibration_dir) / f"{name}.yaml"
        if not path.exists():
            continue
        calib = yaml.safe_load(path.read_text())
        size = (calib["image_width"], calib["image_height"])
        if size != (cam.width, cam.height):
            raise ValueError(
                f"{name}: configured {cam.width}x{cam.height} but {path} was calibrated at {size[0]}x{size[1]}"
            )


def to_lerobot_cameras(cams: dict[str, CameraConfig]) -> str:
    """The value for ELBO_CAMERAS: LeRobot's --robot.cameras mapping."""
    parts = []
    for name, cam in cams.items():
        mode = f"width: {cam.width}, height: {cam.height}, fps: {cam.fps}"
        if cam.kind == "opencv":
            parts.append(f"{name}: {{type: opencv, index_or_path: {cam.device}, {mode}, fourcc: MJPG}}")
        else:
            depth = "true" if cam.use_depth else "false"
            parts.append(
                f"{name}: {{type: intelrealsense, serial_number_or_name: '{cam.serial}', {mode}, use_depth: {depth}}}"
            )
    return "{" + ", ".join(parts) + "}"


def main() -> None:
    if len(sys.argv) != 2:
        sys.exit("usage: fp-lerobot-cameras config/cameras.yaml")
    print(to_lerobot_cameras(load_camera_config(Path(sys.argv[1]))))
