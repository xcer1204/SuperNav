"""Own an Isaac Sim bridge process for one SuperNav episode."""

from __future__ import annotations

from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import time
import urllib.request

from supernav.backends.base import BridgeStartupError
from supernav.backends.isaac.config import isaac_python, process_environment


@contextmanager
def episode_bridge(*, root: Path, config: dict, port: int, log_path: Path, dry_run: bool, live_context: dict | None = None):
    bridge = config.get("bridge", {})
    if dry_run or not bridge.get("per_episode", False):
        yield
        return
    host = str(bridge.get("host", "127.0.0.1"))
    if host != "127.0.0.1":
        raise BridgeStartupError("per_episode Isaac bridge requires host 127.0.0.1")
    with socket.socket() as probe:
        if probe.connect_ex((host, port)) == 0:
            raise BridgeStartupError(f"Bridge port {port} is already occupied")
    env = dict(os.environ)
    env.update(process_environment(config))
    environment = config.get("environment", {})
    if isinstance(environment, dict):
        for key, value in environment.items():
            if str(key).startswith("SUPERNAV_ISAAC_"):
                env[str(key)] = str(value)
    if config.get("visuals_root"):
        env["NAV_ARTIFACTS_DIR"] = str(config["visuals_root"])
    if live_context:
        env["SUPERNAV_LIVE_CONTEXT"] = json.dumps(live_context, ensure_ascii=False)
    # Bind collision geometry per episode; never inherit a previous scene's override.
    env.pop("SUPERNAV_ISAAC_COLLISION_MESH", None)
    if config.get("isaac_collision_mesh"):
        env["SUPERNAV_ISAAC_COLLISION_MESH"] = str(config["isaac_collision_mesh"])
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("a", encoding="utf-8") as log:
        process = subprocess.Popen(
            [isaac_python(config), "-m", "supernav", "isaac-bridge", "--host", host, "--port", str(port), "--session-idle-timeout-s", "0"],
            cwd=root, env=env, stdout=log, stderr=subprocess.STDOUT,
        )
        try:
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            deadline = time.monotonic() + float(bridge.get("startup_timeout_s", 180))
            while True:
                if process.poll() is not None:
                    raise BridgeStartupError(f"Isaac bridge exited; see {log_path}")
                try:
                    with opener.open(f"http://{host}:{port}/healthz", timeout=2) as response:
                        health = json.load(response)
                    if health.get("ok") is True:
                        break
                except (OSError, ValueError):
                    pass
                if time.monotonic() >= deadline:
                    raise BridgeStartupError(f"Isaac bridge startup timed out; see {log_path}")
                time.sleep(0.2)
            yield
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


__all__ = ["episode_bridge"]
