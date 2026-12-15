"""Isaac Sim experiment and MCP configuration."""

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import Any, Mapping

from supernav.paths import python_paths
from supernav.runtime.config import resolve_path
from supernav.runtime.mcp import MCPServerSpec, validate_mcp_config
from supernav.methods.navigation.task_profile import resolve_task_profile


def task_profile_environment(config: Mapping[str, Any], arm_cfg: Mapping[str, Any]) -> dict[str, str]:
    profile = resolve_task_profile(config)
    key = "HAB_MCP_GLOBAL_TASK"
    for environment in ((config.get("mcp") or {}).get("environment", {}), arm_cfg.get("environment", {})):
        if key in environment:
            raise ValueError(f"{key} is derived from benchmark_profile and cannot be set explicitly")
    return {key: "1" if profile.is_global else "0"}


def isaac_python(config: Mapping[str, Any]) -> str:
    environment = config.get("environment", {})
    value = environment.get("python") if isinstance(environment, Mapping) else None
    return str(value or os.environ.get("SUPERNAV_ISAAC_PYTHON") or sys.executable)


def process_environment(config: Mapping[str, Any]) -> dict[str, str]:
    environment: dict[str, str] = {"PYTHONDONTWRITEBYTECODE": "1"}
    paths = python_paths()
    if os.environ.get("PYTHONPATH"):
        paths.append(os.environ["PYTHONPATH"])
    environment["PYTHONPATH"] = os.pathsep.join(dict.fromkeys(paths))
    cfg_env = config.get("environment", {})
    if isinstance(cfg_env, Mapping):
        for key in ("runtime_module", "runtime_factory", "isaac_root", "scene_root"):
            if cfg_env.get(key) is not None:
                environment[f"SUPERNAV_ISAAC_{key.upper()}"] = str(cfg_env[key])
    return environment


def build_mcp_spec(*, workspace_root: Path, config: Mapping[str, Any], arm_cfg: Mapping[str, Any]) -> MCPServerSpec:
    del workspace_root
    mcp = config.get("mcp", {})
    bridge = config.get("bridge", {})
    validate_mcp_config(mcp)
    whitelist = arm_cfg.get("tool_whitelist", [])
    if not isinstance(whitelist, list):
        raise ValueError("arm tool_whitelist must be a list")
    host = str(bridge.get("host", "127.0.0.1"))
    no_proxy = ",".join(dict.fromkeys([host, "127.0.0.1", "localhost", "::1"]))
    env = process_environment(config)
    env.update({
        "NAV_BRIDGE_HOST": host,
        "NAV_BRIDGE_PORT": str(bridge.get("port", 18912)),
        "NAV_BRIDGE_INIT_TIMEOUT_S": str(bridge.get("scene_timeout_s", 600)),
        "HAB_SENSOR_DEPTH": "1" if bool(mcp.get("sensor_depth", True)) else "0",
        "HAB_MCP_TOOL_WHITELIST": ",".join(str(value) for value in whitelist),
        "NO_PROXY": no_proxy,
        "no_proxy": no_proxy,
    })
    for extra in (mcp.get("environment"), arm_cfg.get("environment")):
        if isinstance(extra, Mapping):
            env.update({str(key): str(value) for key, value in extra.items()})
    env.update(task_profile_environment(config, arm_cfg))
    transport = str(mcp.get("transport", "stdio"))
    command = str(mcp.get("command") or sys.executable)
    args = tuple(str(value) for value in mcp.get("args", ("-m", "supernav", "mcp", "--transport", transport)))
    http_args = mcp.get("http_args")
    if http_args is None and args[:3] == ("-m", "supernav", "mcp"):
        http_args = list(args)
        if "--transport" in http_args:
            index = http_args.index("--transport")
            http_args[index + 1] = "streamable-http"
        else:
            http_args.extend(("--transport", "streamable-http"))
    return MCPServerSpec(
        name=str(mcp.get("name", "isaac-sim")), command=command, args=args,
        environment=env, transport=transport,
        http_args=tuple(str(value) for value in http_args) if http_args is not None else None,
    )


__all__ = ["build_mcp_spec", "isaac_python", "process_environment"]
