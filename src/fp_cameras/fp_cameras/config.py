"""config/cameras.yaml: the three study cameras (two on the wrist, the D435 on the scene), by stable device path, and the LeRobot string built from it.

The YAML maps each camera name to its fields:

    wrist_left: {kind: opencv, device: /dev/v4l/by-id/...-video-index0, width: 640, height: 480, fps: 30}
    scene_d435: {kind: intelrealsense, serial: "123456789", width: 640, height: 480, fps: 30, use_depth: true}
"""

import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import yaml

REQUIRED = ("wrist_left", "wrist_right", "scene_d435")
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


FIELDS = {
    "opencv": {"kind": str, "device": str, "width": int, "height": int, "fps": int},
    "intelrealsense": {"kind": str, "serial": str, "width": int, "height": int, "fps": int, "use_depth": bool},
}
OPTIONAL = {"use_depth"}


def _check_entry(name: str, fields) -> None:
    if not isinstance(fields, dict):
        raise ValueError(f"{name}: expected a mapping of fields, got {fields!r}")
    kind = fields.get("kind")
    if kind not in FIELDS:
        raise ValueError(f"{name}: kind {kind!r} is not opencv or intelrealsense")
    allowed = FIELDS[kind]
    unknown = sorted(set(fields) - set(allowed))
    if unknown:
        raise ValueError(f"{name}: unknown fields {', '.join(unknown)} (a {kind} camera has {', '.join(allowed)})")
    missing = sorted(set(allowed) - set(fields) - OPTIONAL)
    if missing:
        raise ValueError(f"{name}: missing fields {', '.join(missing)}")
    for key, value in fields.items():
        # bool is an int in Python: check it explicitly so `fps: true` and `use_depth: 1` are refused.
        if not isinstance(value, allowed[key]) or (allowed[key] is int and isinstance(value, bool)):
            hint = " (quote it: YAML reads unquoted digits as a number, a leading 0 as octal)" if key == "serial" else ""
            raise ValueError(f"{name}: {key} must be a {allowed[key].__name__}, got {value!r}{hint}")
        if isinstance(value, str) and "SET_ME" in value:
            raise ValueError(f"{name}: {key} is still the SET_ME placeholder (fill it in from fp-list-cameras)")


def load_camera_config(path: Path) -> dict[str, CameraConfig]:
    raw = yaml.safe_load(Path(path).read_text()) or {}
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: expected a mapping of camera names")
    missing = [name for name in REQUIRED if name not in raw]
    if missing:
        raise ValueError(f"{path}: missing cameras {', '.join(missing)}")
    cams = {}
    for name, fields in raw.items():
        _check_entry(name, fields)
        cam = CameraConfig(
            name=name,
            kind=fields["kind"],
            device=fields.get("device"),
            serial=fields.get("serial"),
            width=fields["width"],
            height=fields["height"],
            fps=fields["fps"],
            use_depth=fields.get("use_depth", False),
        )
        if cam.kind == "opencv" and not cam.device.startswith(STABLE_PREFIXES):
            raise ValueError(
                f"{name}: device {cam.device!r} must be a by-id or by-path path (/dev/videoN changes on replug)"
            )
        if cam.kind == "intelrealsense" and not cam.serial:
            raise ValueError(f"{name}: a RealSense camera needs its serial (see fp-list-cameras)")
        cams[name] = cam
    by_device: dict[str, str] = {}
    for cam in cams.values():
        if cam.device in by_device:
            raise ValueError(f"{by_device[cam.device]} and {cam.name} use the same device {cam.device}")
        if cam.device:
            by_device[cam.device] = cam.name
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
    cams = load_camera_config(Path(sys.argv[1]))
    check_against_calibration(cams, Path("data/calibration"))  # run from the project root, as pixi tasks are
    print(to_lerobot_cameras(cams))
