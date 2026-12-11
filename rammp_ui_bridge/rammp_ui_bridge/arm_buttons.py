"""The touchscreen's Home and gripper buttons: which of the ``go_home``
engine's actions a tap (an ``arm_control`` event) asks for. No ROS here."""

from __future__ import annotations

from typing import Any

ENGINE = "go_home"
OPEN_AT = 0.10  # the gripper counts as open at or below this (0 open .. 1 closed), as go_home's does
STALE_S = 1.0  # a gripper state older than this is not acted on


class ArmButtonRefused(Exception):
    """The tap does nothing; the message says why."""


def go_home_action(action: Any, gripper: tuple[float, bool, float] | None, now: float) -> str:
    """``gripper``: the last GripperState's (position, present) and when it
    came, on the same clock as ``now``; None before the first."""
    if action == "home_arm":
        return "home"
    if action != "toggle_gripper":
        raise ArmButtonRefused(f"unknown action {action!r}")
    if gripper is None:
        raise ArmButtonRefused("no gripper state yet, so whether it is open is unknown")
    position, present, when = gripper
    if not present:
        raise ArmButtonRefused("the arm reports no gripper")
    if now - when > STALE_S:
        raise ArmButtonRefused(f"the gripper state is {now - when:.1f} s old")
    return "close_gripper" if position <= OPEN_AT else "open_gripper"
