"""The study workspace: pinned LeRobot, the Elbo plugin, and both submodules on the study branch."""

import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True, text=True).stdout.strip()


def test_lerobot_is_pinned():
    import lerobot

    assert lerobot.__version__ == "0.7.0"


def test_elbo_plugin_registers_both_arms():
    from lerobot.robots.config import RobotConfig
    from lerobot.teleoperators.config import TeleoperatorConfig

    import lerobot_robot_elbo  # noqa: F401  (importing registers the two types)

    assert "elbo_follower" in RobotConfig.get_known_choices()
    assert "elbo_leader" in TeleoperatorConfig.get_known_choices()


def test_submodules_are_on_the_study_branch():
    for name in ("elbo", "elbo_lerobot"):
        assert git("-C", name, "rev-parse", "--abbrev-ref", "HEAD") == "find-and-pour"


def test_submodule_tasks_run_without_the_project_env():
    # The project's ROS activation sets PYTHONPATH; leaked into elbo's env it loaded a pytest plugin entry
    # from this env's huggingface_hub, and elbo's ROS pytests were silently dropped.
    out = subprocess.run(
        ["bash", "scripts/in-submodule", "elbo_lerobot/pixi.toml", "python", "-c",
         "import os; print(os.environ.get('PYTHONPATH', '')); print(os.environ['PATH'])"],
        cwd=ROOT, check=True, capture_output=True, text=True,
    ).stdout
    assert str(ROOT / ".pixi") not in out


def test_elbo_ros_ws_points_at_the_submodule():
    assert Path(os.environ["ELBO_ROS_WS"]).resolve() == (ROOT / "elbo").resolve()
