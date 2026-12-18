from pathlib import Path

import pytest
import yaml

from fp_cameras.config import CameraConfig, check_against_calibration, load_camera_config, to_lerobot_cameras

BY_ID = "/dev/v4l/by-id/usb-Innomaker_U20CAM-720P_{}-video-index0"
CAMS = {
    "wrist_left": CameraConfig("wrist_left", "opencv", BY_ID.format("L"), None, 640, 480, 30),
    "wrist_right": CameraConfig("wrist_right", "opencv", BY_ID.format("R"), None, 640, 480, 30),
    "scene_webcam": CameraConfig("scene_webcam", "opencv", "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:2:1.0-video-index0", None, 640, 480, 30),
    "scene_d435": CameraConfig("scene_d435", "intelrealsense", None, "123456789", 640, 480, 30, use_depth=True),
}


def write_config(tmp_path: Path, cams: dict) -> Path:
    raw = {
        name: {k: v for k, v in vars(cam).items() if k != "name" and v is not None}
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


def test_requires_the_four_cameras(tmp_path):
    cams = {k: v for k, v in CAMS.items() if k != "scene_d435"}
    with pytest.raises(ValueError, match="scene_d435"):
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
    assert parsed["wrist_right"]["index_or_path"] == BY_ID.format("R")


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
    assert isinstance(cameras["scene_webcam"], OpenCVCameraConfig)
    assert str(cameras["scene_webcam"].index_or_path) == CAMS["scene_webcam"].device  # by-path has colons
    assert isinstance(cameras["scene_d435"], RealSenseCameraConfig)
    assert cameras["scene_d435"].serial_number_or_name == "123456789" and cameras["scene_d435"].use_depth
