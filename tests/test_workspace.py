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


def test_submodules_are_pinned_to_the_study_branch():
    # A fresh `git clone --recurse-submodules` checks submodules out at a detached HEAD, so the test asks
    # whether the pinned commit is on the fork's study branch, not which branch is checked out.
    for name in ("elbo", "elbo_lerobot"):
        head = git("-C", name, "rev-parse", "HEAD")
        subprocess.run(["git", "-C", name, "merge-base", "--is-ancestor", head, "origin/find-and-pour"],
                       cwd=ROOT, check=True)


def submodule_env(manifest: str) -> dict[str, str]:
    out = subprocess.run(["bash", "scripts/in-submodule", manifest, "printenv", "-0"],
                         cwd=ROOT, check=True, capture_output=True, text=True).stdout
    return dict(line.split("=", 1) for line in out.split("\0") if "=" in line)


def test_submodule_tasks_run_without_the_project_env():
    # A nested `pixi run` keeps the outer activation. The project's PYTHONPATH in elbo's env made pytest load a
    # plugin entry from this env's huggingface_hub, and elbo's ROS pytests were silently dropped.
    for manifest in ("elbo/pixi.toml", "elbo_lerobot/pixi.toml"):
        env = submodule_env(manifest)
        leaked = {k: v for k, v in env.items() if str(ROOT / ".pixi") in v}
        assert not leaked, f"{manifest}: {sorted(leaked)}"
    lr = submodule_env("elbo_lerobot/pixi.toml")
    assert "ROS_DISTRO" not in lr and "CMAKE_GENERATOR" not in lr  # the project's, not elbo_lerobot's


def test_elbo_lerobot_finds_the_submodule_workspace():
    # elbo_lerobot copies the follower calibration from $ELBO_ROS_WS before every teleoperate and record.
    ws = submodule_env("elbo_lerobot/pixi.toml")["ELBO_ROS_WS"]
    assert Path(ws).resolve() == (ROOT / "elbo").resolve()
