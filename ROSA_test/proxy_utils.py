"""Helpers for process-local proxy environment cleanup."""

from __future__ import annotations

import os


def clean_invalid_proxy_env() -> list[str]:
    """Remove unsupported socks:// ALL_PROXY variables from this Python process.

    langchain_openai/httpx reject proxy URLs that use the plain ``socks://``
    scheme. This function only touches ``ALL_PROXY`` and ``all_proxy`` in
    ``os.environ`` for the current process. It does not change system proxy
    settings and intentionally leaves HTTP(S) proxy variables alone.
    """

    removed = []
    for key in ("ALL_PROXY", "all_proxy"):
        value = os.environ.get(key, "")
        if value.lower().startswith("socks://"):
            os.environ.pop(key, None)
            removed.append(key)
    return removed
