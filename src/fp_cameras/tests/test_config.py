from pathlib import Path

import pytest
import yaml

from fp_cameras.config import CameraConfig, check_against_calibration, load_camera_config, to_lerobot_cameras

BY_ID = "/dev/v4l/by-id/usb-Innomaker_U20CAM-720P_{}-video-index0"
BY_PATH = "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:2:1.0-video-index0"  # has colons
CAMS = {
    "wrist_left": CameraConfig("wrist_left", "opencv", BY_ID.format("L"), None, 640, 480, 30),
    "wrist_right": CameraConfig("wrist_right", "opencv", BY_PATH, None, 640, 480, 30),
    "scene_d435": CameraConfig("scene_d435", "intelrealsense", None, "123456789", 640, 480, 30, use_depth=True),
}


def write_config(tmp_path: Path, cams: dict) -> Path:
    raw = {
        name: {k: v for k, v in vars(cam).items()
               if k != "name" and v is not None and not (k == "use_depth" and cam.kind == "opencv")}
        for name, cam in cams.items()
    }
    path = tmp_path / "cameras.yaml"
    path.write_text(yaml.safe_dump(raw))
    return path


def test_loads_a_valid_config(tmp_path):
    assert load_camera_config(write_config(tmp_path, CAMS)) == CAMS


def test_rejects_unstable_device_paths(tmp_path):
    cams = dict(CAMS, wrist_left=CameraConfig("wrist_left", "opencv", "/dev/video2", None, 640, 480, 30))
    with pytest.raises(ValueError, match="by-id or by-path"):
        load_camera_config(write_config(tmp_path, cams))


def test_the_study_has_three_cameras():
    # Two wrist cameras and the D435. The scene webcam was dropped on 2026-12-18 (sensor necessity check).
    from fp_cameras.config import REQUIRED

    assert REQUIRED == ("wrist_left", "wrist_right", "scene_d435")


@pytest.mark.parametrize("name", ["wrist_left", "wrist_right", "scene_d435"])
def test_requires_each_of_the_three_cameras(tmp_path, name):
    cams = {k: v for k, v in CAMS.items() if k != name}
    with pytest.raises(ValueError, match=f"missing cameras {name}"):
        load_camera_config(write_config(tmp_path, cams))


def test_realsense_needs_a_serial(tmp_path):
    cams = dict(CAMS, scene_d435=CameraConfig("scene_d435", "intelrealsense", None, None, 640, 480, 30, use_depth=True))
    with pytest.raises(ValueError, match="serial"):
        load_camera_config(write_config(tmp_path, cams))


def test_mode_must_match_calibration(tmp_path):
    (tmp_path / "wrist_left.yaml").write_text(yaml.safe_dump({"image_width": 1280, "image_height": 720}))
    with pytest.raises(ValueError, match="1280"):
        check_against_calibration(CAMS, tmp_path)


def test_missing_calibration_is_allowed(tmp_path):
    (tmp_path / "wrist_right.yaml").write_text(yaml.safe_dump({"image_width": 640, "image_height": 480}))
    check_against_calibration(CAMS, tmp_path)


def test_lerobot_string_has_the_plugin_fields():
    s = to_lerobot_cameras(CAMS)
    assert "wrist_left: {type: opencv, index_or_path: /dev/v4l/by-id/" in s and "fourcc: MJPG" in s
    assert "scene_d435: {type: intelrealsense, serial_number_or_name: '123456789'" in s and "use_depth: true" in s


def test_lerobot_string_parses_back_to_the_same_cameras():
    parsed = yaml.safe_load(to_lerobot_cameras(CAMS))
    assert set(parsed) == set(CAMS)
    assert parsed["scene_d435"]["serial_number_or_name"] == "123456789"  # stays a string, not an int
    assert parsed["wrist_right"]["index_or_path"] == BY_PATH


def test_lerobot_cli_accepts_the_string():
    # What `lerobot-teleoperate --robot.cameras=$ELBO_CAMERAS` does with it.
    from dataclasses import dataclass

    import draccus
    import lerobot_robot_elbo  # noqa: F401
    from lerobot.cameras.opencv import OpenCVCameraConfig
    from lerobot.cameras.realsense import RealSenseCameraConfig
    from lerobot.robots.config import RobotConfig

    @dataclass
    class Cli:
        robot: RobotConfig

    args = ["--robot.type=elbo_follower", "--robot.port=/dev/null", f"--robot.cameras={to_lerobot_cameras(CAMS)}"]
    cameras = draccus.parse(Cli, args=args).robot.cameras
    assert isinstance(cameras["wrist_right"], OpenCVCameraConfig)
    assert str(cameras["wrist_right"].index_or_path) == BY_PATH  # by-path has colons
    assert isinstance(cameras["scene_d435"], RealSenseCameraConfig)
    assert cameras["scene_d435"].serial_number_or_name == "123456789" and cameras["scene_d435"].use_depth


def write_raw(tmp_path: Path, **changes) -> Path:
    """cameras.yaml from CAMS with some entries replaced by raw YAML text."""
    path = write_config(tmp_path, CAMS)
    lines = [line for line in path.read_text().splitlines()]
    text = yaml.safe_load("\n".join(lines))
    body = yaml.safe_dump({k: v for k, v in text.items() if k not in changes})
    path.write_text(body + "".join(f"{name}: {entry}\n" for name, entry in changes.items()))
    return path


def test_unquoted_serial_is_refused(tmp_path):
    # YAML 1.1 reads 036522072133 as an octal number: str() would give '4115166299'.
    path = write_raw(tmp_path, scene_d435="{kind: intelrealsense, serial: 036522072133, width: 640, height: 480, fps: 30}")
    with pytest.raises(ValueError, match="quote"):
        load_camera_config(path)


def test_unknown_field_is_refused(tmp_path):
    path = write_raw(tmp_path, scene_d435="{kind: intelrealsense, serial: '1', width: 640, height: 480, fps: 30, usedepth: true}")
    with pytest.raises(ValueError, match="usedepth"):
        load_camera_config(path)


def test_field_types_are_checked(tmp_path):
    path = write_raw(tmp_path, scene_d435="{kind: intelrealsense, serial: '1', width: 640, height: 480, fps: 30, use_depth: 'false'}")
    with pytest.raises(ValueError, match="use_depth"):
        load_camera_config(path)


def test_missing_field_names_the_camera(tmp_path):
    path = write_raw(tmp_path, wrist_right="{kind: opencv, device: /dev/v4l/by-id/usb-x-video-index0, width: 640, fps: 30}")
    with pytest.raises(ValueError, match="wrist_right.*height"):
        load_camera_config(path)


def test_two_cameras_on_one_device_are_refused(tmp_path):
    cams = dict(CAMS, wrist_right=CameraConfig("wrist_right", "opencv", BY_ID.format("L"), None, 640, 480, 30))
    with pytest.raises(ValueError, match="wrist_left.*wrist_right|same device"):
        load_camera_config(write_config(tmp_path, cams))


def test_committed_template_is_refused_until_filled():
    with pytest.raises(ValueError, match="SET_ME"):
        load_camera_config(Path(__file__).resolve().parents[3] / "config" / "cameras.yaml")


def test_cli_refuses_a_mode_the_intrinsics_were_not_calibrated_at(tmp_path, monkeypatch, capsys):
    from fp_cameras import config

    path = write_config(tmp_path, CAMS)
    (tmp_path / "data" / "calibration").mkdir(parents=True)
    (tmp_path / "data" / "calibration" / "wrist_left.yaml").write_text(yaml.safe_dump({"image_width": 1280, "image_height": 720}))
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("sys.argv", ["fp-lerobot-cameras", str(path)])
    with pytest.raises(ValueError, match="1280"):
        config.main()
    assert capsys.readouterr().out == ""  # nothing for `$(...)` to capture


def test_elbo_lerobot_env_can_open_every_camera_kind():
    # lerobot-teleoperate runs in elbo_lerobot's env, not this one: it must have the RealSense driver too.
    import subprocess

    root = Path(__file__).resolve().parents[3]
    code = (
        "from lerobot.cameras.realsense import RealSenseCameraConfig\n"
        "from lerobot.cameras.utils import make_cameras_from_configs\n"
        "make_cameras_from_configs({'d': RealSenseCameraConfig(serial_number_or_name='1', width=640, height=480, fps=30)})\n"
    )
    subprocess.run(["bash", "scripts/in-submodule", "elbo_lerobot/pixi.toml", "python", "-c", code],
                   cwd=root, check=True, capture_output=True, text=True)


def test_committed_template_names_exactly_the_required_cameras():
    from fp_cameras.config import REQUIRED

    template = yaml.safe_load((Path(__file__).resolve().parents[3] / "config" / "cameras.yaml").read_text())
    assert tuple(template) == REQUIRED
