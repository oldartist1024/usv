"""Subprocess-based ROS CLI bridge for Python 3.9 ROSA tools.

This module deliberately does not import rospy. It talks to ROS Noetic through
command-line tools after sourcing the ROS and catkin workspace environments.
"""

from __future__ import annotations

import shlex
import subprocess
from pathlib import Path


WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
ROS_SETUP = "/opt/ros/noetic/setup.bash"
WORKSPACE_SETUP = str(WORKSPACE_ROOT / "devel" / "setup.bash")


def run_ros_command(command: str, timeout: int = 5) -> str:
    """Run a ROS CLI command through bash with ROS environments sourced."""

    shell_command = (
        f"source {shlex.quote(ROS_SETUP)} && "
        f"source {shlex.quote(WORKSPACE_SETUP)} && "
        f"{command}"
    )

    try:
        result = subprocess.run(
            ["bash", "-lc", shell_command],
            cwd=str(WORKSPACE_ROOT),
            text=True,
            capture_output=True,
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        return (
            f"ROS command timed out after {timeout}s: {command}\n"
            f"Partial stdout: {exc.stdout or ''}\n"
            f"Partial stderr: {exc.stderr or ''}"
        )
    except Exception as exc:
        return f"ROS command failed to start: {command}\n{type(exc).__name__}: {exc}"

    output_parts = []
    if result.stdout.strip():
        output_parts.append(result.stdout.strip())
    if result.stderr.strip():
        output_parts.append(f"stderr:\n{result.stderr.strip()}")
    output = "\n".join(output_parts).strip()

    if result.returncode != 0:
        detail = output or "(no output)"
        return f"ROS command exited with code {result.returncode}: {command}\n{detail}"
    return output or "(no output)"


def list_topics() -> str:
    """Return the current ROS topic list."""

    return run_ros_command("rostopic list", timeout=5)


def list_nodes() -> str:
    """Return the current ROS node list."""

    return run_ros_command("rosnode list", timeout=5)


def list_services() -> str:
    """Return the current ROS service list."""

    return run_ros_command("rosservice list", timeout=5)


def topic_info(topic_name: str) -> str:
    """Return rostopic info for one topic."""

    return run_ros_command(f"rostopic info {shlex.quote(topic_name)}", timeout=5)


def topic_hz(topic_name: str, duration: int = 5) -> str:
    """Measure topic frequency for a short bounded duration."""

    quoted = shlex.quote(topic_name)
    safe_duration = max(2, min(int(duration), 15))
    return run_ros_command(f"timeout {safe_duration} rostopic hz {quoted}", timeout=safe_duration + 2)


def echo_once(topic_name: str, timeout: int = 5) -> str:
    """Return a single message from a ROS topic."""

    quoted = shlex.quote(topic_name)
    return run_ros_command(f"rostopic echo -n 1 {quoted}", timeout=timeout)


def publish_once(topic_name: str, msg_type: str, msg_yaml: str) -> str:
    """Publish one ROS message using rostopic pub -1."""

    command = (
        f"rostopic pub -1 {shlex.quote(topic_name)} "
        f"{shlex.quote(msg_type)} {shlex.quote(msg_yaml)}"
    )
    return run_ros_command(command, timeout=8)


def call_service(service_name: str, srv_args: str = "") -> str:
    """Call a ROS service with optional raw service arguments."""

    command = f"rosservice call {shlex.quote(service_name)}"
    if srv_args:
        command = f"{command} {srv_args}"
    return run_ros_command(command, timeout=8)
