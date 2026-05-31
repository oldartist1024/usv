"""Main entry point for the USV ROSA agent."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Iterable

from dotenv import load_dotenv
from langchain_openai import ChatOpenAI
from rosa import ROSA

from proxy_utils import clean_invalid_proxy_env
from usv_prompts import usv_prompts
from usv_tools import USV_TOOLS


class CustomOnlyROSATools:
    """ROSA tool container that avoids importing rospy-based default ROS1 tools."""

    def __init__(self, ros_version: int, blacklist: list[str] | None = None):
        self._tools = []

    def add_tools(self, tools: Iterable) -> None:
        self._tools.extend(tools)

    def add_packages(self, tool_packages: Iterable, blacklist: list[str] | None = None) -> None:
        for package in tool_packages:
            for name in dir(package):
                value = getattr(package, name)
                if hasattr(value, "name") and hasattr(value, "func"):
                    self._tools.append(value)

    def get_tools(self) -> list:
        return self._tools


def patch_rosa_for_custom_tools_only() -> None:
    """Prevent jpl-rosa from importing rospy/rostopic default ROS1 tools."""

    import rosa.rosa as rosa_module

    rosa_module.ROSATools = CustomOnlyROSATools


def patch_rosa_for_simulation_only() -> None:
    """Backward-compatible alias for older test scripts."""

    patch_rosa_for_custom_tools_only()


def load_required_env() -> tuple[str, str, str]:
    load_dotenv(Path(__file__).with_name(".env"))

    api_key = os.getenv("OPENAI_API_KEY")
    base_url = os.getenv("OPENAI_BASE_URL")
    model = os.getenv("OPENAI_MODEL")
    missing = [
        name
        for name, value in {
            "OPENAI_API_KEY": api_key,
            "OPENAI_BASE_URL": base_url,
            "OPENAI_MODEL": model,
        }.items()
        if not value
    ]
    if missing:
        raise RuntimeError(f"Missing required environment variables: {', '.join(missing)}")

    return api_key, base_url, model


def create_llm() -> ChatOpenAI:
    api_key, base_url, model = load_required_env()
    return ChatOpenAI(
        model=model,
        api_key=api_key,
        base_url=base_url,
        temperature=0,
    )


def create_agent(verbose: bool = False) -> ROSA:
    patch_rosa_for_custom_tools_only()
    llm = create_llm()
    return ROSA(
        ros_version=1,
        llm=llm,
        tools=USV_TOOLS,
        prompts=usv_prompts,
        verbose=verbose,
        streaming=False,
    )


def run_interactive() -> int:
    clean_invalid_proxy_env()
    _, base_url, model = load_required_env()
    agent = create_agent()

    print("USV ROSA Agent with ROS CLI bridge is ready.")
    print(f"Model: {model}")
    print(f"Base URL: {base_url}")
    print("Type exit, quit, or 退出 to stop.")

    while True:
        try:
            user_input = input("请输入无人船指令 > ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0

        if not user_input:
            continue
        if user_input.lower() in {"exit", "quit"} or user_input == "退出":
            return 0

        print(agent.invoke(user_input))


if __name__ == "__main__":
    raise SystemExit(run_interactive())
