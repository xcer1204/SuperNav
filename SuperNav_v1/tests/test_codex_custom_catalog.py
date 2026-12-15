import json
from types import SimpleNamespace

import pytest

from supernav.runtime.codex_direct import direct_mcp_overrides


def test_explicit_relay_catalog_does_not_query_openai_catalog(tmp_path, monkeypatch):
    source = tmp_path / "relay.json"
    source.write_text(json.dumps({"models": [{"slug": "step-5", "tool_mode": "code_mode_only"}]}))
    monkeypatch.setattr("supernav.runtime.codex_direct.subprocess.run",
                        lambda *a, **k: pytest.fail("must not query native model catalog"))
    overrides = direct_mcp_overrides("codex", tmp_path, {}, "step-5", [], model_catalog=source)
    assert "features.code_mode=false" in overrides
    saved = json.loads((tmp_path / "direct_mcp_models.json").read_text())
    assert saved["models"][0]["slug"] == "step-5"
    assert saved["models"][0]["tool_mode"] == "direct"
    assert saved["models"][0]["supports_search_tool"] is False
    assert json.loads(source.read_text())["models"][0]["tool_mode"] == "code_mode_only"


def test_custom_catalog_still_rejects_unlisted_model(tmp_path):
    source = tmp_path / "relay.json"
    source.write_text(json.dumps({"models": [{"slug": "step-5"}]}))
    with pytest.raises(ValueError, match="absent from Codex catalog"):
        direct_mcp_overrides("codex", tmp_path, {}, "wrong-name", [], model_catalog=source)


def test_direct_mcp_accepts_inherited_user_model(tmp_path, monkeypatch):
    codex_home = tmp_path / "codex_home"
    codex_home.mkdir()
    (codex_home / "config.toml").write_text('model = "user-model"\n')
    source = tmp_path / "catalog.json"
    source.write_text(json.dumps({"models": [{"slug": "user-model"}]}))
    monkeypatch.setattr("supernav.runtime.codex_direct.subprocess.run",
                        lambda *a, **k: pytest.fail("must not query native model catalog"))
    overrides = direct_mcp_overrides(
        "codex", tmp_path, {"CODEX_HOME": str(codex_home)}, None, [], model_catalog=source
    )
    assert "features.code_mode=false" in overrides


def test_explicit_model_overrides_inherited_model(tmp_path):
    (tmp_path / "config.toml").write_text('model = "user-model"\n')
    source = tmp_path / "catalog.json"
    source.write_text(json.dumps({"models": [{"slug": "explicit-model"}]}))
    direct_mcp_overrides(
        "codex", tmp_path, {"CODEX_HOME": str(tmp_path)}, "explicit-model", [],
        model_catalog=source,
    )


def test_missing_inherited_model_has_actionable_error(tmp_path):
    with pytest.raises(ValueError, match="inherited Codex config.toml"):
        direct_mcp_overrides("codex", tmp_path, {"CODEX_HOME": str(tmp_path)}, None, [])


def test_inherited_model_missing_from_builtin_uses_user_cache(tmp_path, monkeypatch):
    (tmp_path / "config.toml").write_text('model = "gpt-6.1-sol"\n')
    cached = tmp_path / "models_cache.json"
    cached.write_text(json.dumps({
        "identity": {"account": "private"},
        "models": [{"slug": "gpt-6.1-sol", "context_window": 128000,
                    "input_modalities": ["text", "image"],
                    "default_reasoning_summary": "auto",
                    "model_messages": {"instructions_template": "Selected model instructions"}},
                   {"slug": "unrelated-cache-model"}],
    }))
    monkeypatch.setattr(
        "supernav.runtime.codex_direct.subprocess.run",
        lambda *a, **k: SimpleNamespace(
            stdout=json.dumps({"models": [{"slug": "older-model"}]})
        ),
    )
    direct_mcp_overrides(
        "codex", tmp_path, {"CODEX_HOME": str(tmp_path)}, None, [],
        cached_model_catalog=cached,
    )
    saved = json.loads((tmp_path / "direct_mcp_models.json").read_text())
    assert set(saved) == {"models"}
    assert saved["models"] == [{
        "slug": "gpt-6.1-sol", "context_window": 128000,
        "input_modalities": ["text", "image"], "tool_mode": "direct",
        "supports_search_tool": False, "default_reasoning_summary": "auto",
        "model_messages": {"instructions_template": "Selected model instructions"},
        "base_instructions": "Selected model instructions",
        "supports_reasoning_summaries": True, "supports_parallel_tool_calls": False,
    }]
    assert "tool_mode" not in json.loads(cached.read_text())["models"][0]


def test_explicit_catalog_rejects_model_even_if_user_cache_contains_it(tmp_path):
    source = tmp_path / "explicit.json"
    source.write_text(json.dumps({"models": [{"slug": "configured-model"}]}))
    cached = tmp_path / "models_cache.json"
    cached.write_text(json.dumps({"models": [{"slug": "gpt-6.1-sol"}]}))
    with pytest.raises(ValueError, match="absent from Codex catalog: gpt-6.1-sol"):
        direct_mcp_overrides(
            "codex", tmp_path, {}, "gpt-6.1-sol", [],
            model_catalog=source, cached_model_catalog=cached,
        )


def test_cache_does_not_substitute_a_different_model(tmp_path, monkeypatch):
    cached = tmp_path / "models_cache.json"
    cached.write_text(json.dumps({"models": [{"slug": "cached-model"}]}))
    monkeypatch.setattr(
        "supernav.runtime.codex_direct.subprocess.run",
        lambda *a, **k: SimpleNamespace(
            stdout=json.dumps({"models": [{"slug": "older-model"}]})
        ),
    )
    with pytest.raises(ValueError, match="absent from Codex catalog: unknown-model"):
        direct_mcp_overrides(
            "codex", tmp_path, {}, "unknown-model", [], cached_model_catalog=cached,
        )
