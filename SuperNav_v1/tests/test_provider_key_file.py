import pytest
from supernav.runtime.providers import provider_environment, validate_provider_environment


def test_private_key_file_is_child_only_and_explicit_environment_wins(tmp_path, monkeypatch):
    key = tmp_path / "relay.key"
    key.write_text("test-local-token\n")
    key.chmod(0o600)
    cfg = {"provider": {"id": "relay", "base_url": "https://example.invalid/v1",
                        "env_key": "TEST_RELAY_KEY", "key_file": str(key)}}
    monkeypatch.delenv("TEST_RELAY_KEY", raising=False)
    assert provider_environment(cfg) == {"TEST_RELAY_KEY": "test-local-token"}
    validate_provider_environment(cfg)
    import os
    assert "TEST_RELAY_KEY" not in os.environ
    monkeypatch.setenv("TEST_RELAY_KEY", "explicit-token")
    assert provider_environment(cfg) == {}


def test_world_readable_key_is_rejected(tmp_path, monkeypatch):
    key = tmp_path / "relay.key"
    key.write_text("test-local-token")
    key.chmod(0o644)
    cfg = {"provider": {"id": "relay", "base_url": "https://example.invalid/v1",
                        "env_key": "TEST_RELAY_KEY", "key_file": str(key)}}
    monkeypatch.delenv("TEST_RELAY_KEY", raising=False)
    with pytest.raises(ValueError, match="mode 600"):
        provider_environment(cfg)
