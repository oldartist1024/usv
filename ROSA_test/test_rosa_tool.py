"""Interactive test for natural language tool selection with ROSA."""

from __future__ import annotations

import os
from pathlib import Path

from dotenv import load_dotenv
from langchain_openai import ChatOpenAI
from rosa import ROSA

from agent_main import patch_rosa_for_simulation_only
from proxy_utils import clean_invalid_proxy_env
from usv_prompts import usv_prompts
from usv_tools import USV_TOOLS


TEST_COMMANDS = [
    "现在无人船状态怎么样？",
    "去 A 点",
    "去一个不存在的点",
    "开始 test_route 巡航",
    "返回码头",
    "停止当前任务",
    "有哪些可用航点？",
    "有哪些可用路线？",
]


def main() -> int:
    clean_invalid_proxy_env()
    load_dotenv(Path(__file__).with_name(".env"))

    model = os.getenv("OPENAI_MODEL")
    api_key = os.getenv("OPENAI_API_KEY")
    base_url = os.getenv("OPENAI_BASE_URL")
    missing = [
        name
        for name, value in {
            "OPENAI_MODEL": model,
            "OPENAI_API_KEY": api_key,
            "OPENAI_BASE_URL": base_url,
        }.items()
        if not value
    ]
    if missing:
        print(f"Missing required environment variables: {', '.join(missing)}")
        return 1

    print(f"Model: {model}")
    print(f"Base URL: {base_url}")
    print("Suggested test commands:")
    for command in TEST_COMMANDS:
        print(f"- {command}")
    print("Type exit, quit, or 退出 to stop.")

    llm = ChatOpenAI(
        model=model,
        api_key=api_key,
        base_url=base_url,
        temperature=0,
    )

    patch_rosa_for_simulation_only()
    agent = ROSA(
        ros_version=1,
        llm=llm,
        tools=USV_TOOLS,
        prompts=usv_prompts,
        streaming=False,
    )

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
    raise SystemExit(main())
