"""Smoke test for the DeepSeek OpenAI-compatible chat API."""

from __future__ import annotations

import os
from pathlib import Path

from dotenv import load_dotenv
from langchain_openai import ChatOpenAI

from proxy_utils import clean_invalid_proxy_env


def _mask_key(value: str) -> str:
    if len(value) <= 8:
        return "*" * len(value)
    return f"{value[:4]}...{value[-4:]}"


def main() -> int:
    clean_invalid_proxy_env()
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
        print(f"Missing required environment variables: {', '.join(missing)}")
        return 1

    print(f"Model: {model}")
    print(f"Base URL: {base_url}")
    print(f"API Key: {_mask_key(api_key)}")

    try:
        llm = ChatOpenAI(
            model=model,
            temperature=0,
            api_key=api_key,
            base_url=base_url,
        )
        response = llm.invoke("用一句话回答：你能否作为 ROS Agent 的语言模型？")
    except Exception as exc:
        print("DeepSeek API test failed.")
        print(f"Error type: {type(exc).__name__}")
        print(f"Error detail: {exc}")
        return 1

    print("DeepSeek API test succeeded.")
    print(f"Response: {response.content}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
