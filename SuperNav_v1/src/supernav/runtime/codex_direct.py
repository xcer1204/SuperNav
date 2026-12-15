from __future__ import annotations

import json
import subprocess
from pathlib import Path
from typing import Mapping

try:
    import tomllib
except ImportError:  # pragma: no cover
    import tomli as tomllib


def direct_mcp_overrides(
    command: str,
    project_dir: Path,
    environment: Mapping[str, str],
    model: str | None,
    provider_overrides: list[str],
    model_catalog: str | Path | None = None,
    cached_model_catalog: str | Path | None = None,
) -> list[str]:
    if not model and environment.get("CODEX_HOME"):
        # The user provider mode inherits its model in the run-local config,
        # rather than passing a model override on the command line.
        config_path = Path(environment["CODEX_HOME"]) / "config.toml"
        if config_path.is_file():
            with config_path.open("rb") as stream:
                configured_model = tomllib.load(stream).get("model")
            if isinstance(configured_model, str) and configured_model.strip():
                model = configured_model.strip()
    if not model:
        raise ValueError(
            "Direct MCP experiments require a model in the experiment config "
            "or inherited Codex config.toml"
        )
    if model_catalog:
        # Third-party model IDs are not necessarily in the OpenAI catalog.
        # Require explicit client metadata rather than silently relabeling GPT.
        catalog = json.loads(Path(model_catalog).read_text(encoding="utf-8"))
    else:
        result = subprocess.run(
            [command, "debug", "models", *provider_overrides],
            cwd=project_dir,
            env=dict(environment),
            capture_output=True,
            text=True,
            timeout=60,
            check=True,
        )
        catalog = json.loads(result.stdout)
    models = catalog["models"]
    if (
        not model_catalog
        and not any(entry["slug"] == model for entry in models)
        and cached_model_catalog
        and Path(cached_model_catalog).is_file()
    ):
        # The installed CLI's built-in catalog can lag behind the user's
        # refreshed model cache. Keep the real metadata for the selected model.
        cached = json.loads(Path(cached_model_catalog).read_text(encoding="utf-8"))
        cached_models = cached.get("models", [])
        cached_entry = next((entry for entry in cached_models if entry["slug"] == model), None)
        if cached_entry is not None:
            entry = dict(cached_entry)
            # Desktop caches use a newer schema than some installed CLIs.
            # Reuse this model's instructions and conservative legacy defaults.
            messages = entry.get("model_messages") or {}
            entry.setdefault("base_instructions", messages.get("instructions_template", ""))
            entry.setdefault(
                "supports_reasoning_summaries",
                entry.get("default_reasoning_summary") not in (None, "none"),
            )
            entry.setdefault("supports_parallel_tool_calls", False)
            models = [entry]
            # Cache identity, timestamps and other account metadata are not
            # part of the model catalog passed to the episode's Codex process.
            catalog = {"models": models}
    if not any(entry["slug"] == model for entry in models):
        raise ValueError(
            f"Requested model is absent from Codex catalog: {model}. "
            "Configure agents.codex.model_catalog_file with this model's metadata "
            "or refresh the user's Codex model cache."
        )
    # 使用真实模型目录，将 MCP 工具直接暴露给模型。
    for entry in models:
        entry["tool_mode"] = "direct"
        entry["supports_search_tool"] = False
    catalog_path = project_dir.resolve() / "direct_mcp_models.json"
    catalog_path.write_text(json.dumps(catalog, ensure_ascii=False, indent=2))
    return [
        "-c", f"model_catalog_json={json.dumps(str(catalog_path))}",
        "-c", "features.code_mode=false",
        "-c", "features.code_mode_only=false",
    ]


def validate_direct_mcp_session(session_path: Path) -> None:
    with session_path.open() as stream:
        for line_number, line in enumerate(stream, 1):
            event = json.loads(line)
            if event.get("type") != "response_item":
                continue
            payload = event["payload"]
            if payload.get("type") in ("custom_tool_call", "function_call"):
                if payload.get("name") in ("exec", "js", "js_repl"):
                    raise RuntimeError(
                        f"Code Mode call violates direct MCP policy: {session_path}:{line_number}"
                    )
