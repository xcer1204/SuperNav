"""Catalog selection must preserve task metadata and keep evaluation task-specific."""
import importlib.util
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

from supernav.backends.isaac.experiment import IsaacBackend
from supernav.experiments.config import load_experiment_config
from supernav.runtime.config import merged_arm

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("isaac_task_launcher", ROOT / "scripts/run_isaac_task.py")
launcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launcher)


def test_catalog_includes_existing_task():
    rows = launcher.task_rows(ROOT / "configs/tasks/isaac-tasks.json")
    row = next(r for r in rows if r["task_id"] == "three-mcdonalds-cake")
    assert len(row["targets"]) == 2
    assert row["isaac_evaluation_file"].endswith("isaac-three-mcdonalds-cake.regions.json")


def test_duplicate_ids_across_includes_are_rejected(tmp_path):
    row = {"task_id": "duplicate", "slug": "duplicate", "text": "Synthetic task"}
    (tmp_path / "child.json").write_text(json.dumps({"instructions": [row]}))
    catalog = tmp_path / "catalog.json"
    catalog.write_text(json.dumps({"includes": ["child.json"], "instructions": [row]}))
    with pytest.raises(ValueError, match="Duplicate"):
        launcher.task_rows(catalog)


def test_listing_does_not_launch_navigation(monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", ["run_isaac_task.py", "--list"])
    monkeypatch.setattr(launcher.os, "execv", lambda *args: pytest.fail("listing launched navigation"))
    assert launcher.main() == 0
    assert "three-mcdonalds-cake" in capsys.readouterr().out


def test_selected_task_keeps_metadata_and_cli_overrides(tmp_path, monkeypatch):
    row = {"task_id": "second", "slug": "second", "text": "A synthetic second task",
           "scene": "/synthetic.usd", "spawn": {"position": [1, 2, 3]}}
    first = {"task_id": "first", "slug": "first", "text": "A different synthetic task"}
    catalog = tmp_path / "tasks.json"
    catalog.write_text(json.dumps({"instructions": [first, row]}))
    monkeypatch.setattr(sys, "argv", ["run_isaac_task.py", "--task-file", str(catalog),
                                     "--task-id", "second", "--dry-run"])
    calls = []
    monkeypatch.setattr(launcher.os, "execv", lambda executable, command: calls.append(command))
    launcher.main()
    command = calls[0]
    assert command[command.index("--instruction") + 1] == row["text"]
    assert json.loads(command[command.index("--metadata") + 1]) == row
    assert command[-1] == "--dry-run"


def prepare(config, metadata):
    arm = merged_arm(config, "default")
    task = IsaacBackend().prepare_task(
        config, SimpleNamespace(metadata=metadata, task_id=metadata["task_id"], instruction=metadata["text"]),
        arm, ROOT)
    return task, arm


def test_new_single_task_does_not_inherit_route_evaluation():
    config = load_experiment_config(ROOT / "configs/experiments/isaac-tasks-codex.json")
    config["isaac_evaluation_file"] = "some-other-task.json"
    task, arm = prepare(config, {"task_id": "synthetic", "text": "Find one synthetic goal",
                                 "scene": "/synthetic.usd", "spawn": {"position": [1, 2, 3]}})
    assert config["isaac_evaluation_file"] is None
    assert config["prompts_dir"] == "configs/benchmarks/global_task/prompts"
    assert "hab_nav_goals" not in arm["tool_whitelist"]
    assert arm["skill_name"] == "global-navigation-geo-based-executor"
    assert task.scene == "/synthetic.usd" and task.spawn["position"] == [1, 2, 3]


def test_existing_multi_task_selects_its_own_evaluation():
    config = load_experiment_config(ROOT / "configs/experiments/isaac-tasks-codex.json")
    row = launcher.task_rows(ROOT / "configs/tasks/isaac-tasks.json")[0]
    task, arm = prepare(config, row)
    assert config["isaac_evaluation_file"] == row["isaac_evaluation_file"]
    assert config["prompts_dir"] == "configs/benchmarks/multi_global_task/prompts"
    assert arm["skill_name"] == "multi-global-navigation-geo-based-executor"
    assert "hab_nav_goals" in arm["tool_whitelist"]
    assert "ORDERED GOALS (2 total)" in task.instruction
    goals = json.loads(arm["_benchmark_process_environment"]["HAB_MCP_NAV_GOALS_JSON"])
    assert len(goals["targets"]) == 2 and goals["ordered"] is True


def test_new_unordered_task_uses_goal_ledger_without_route_evaluation():
    config = load_experiment_config(ROOT / "configs/experiments/isaac-tasks-codex.json")
    _, arm = prepare(config, {"task_id": "synthetic", "text": "Find both synthetic goals", "ordered": False,
                             "targets": [{"index": 1, "description": "a"}, {"index": 2, "description": "b"}]})
    goals = json.loads(arm["_benchmark_process_environment"]["HAB_MCP_NAV_GOALS_JSON"])
    assert goals["ordered"] is False
    assert config["isaac_evaluation_file"] is None


def launch(monkeypatch, *args):
    monkeypatch.setattr(sys, "argv", ["run_isaac_task.py", *args])
    commands = []
    monkeypatch.setattr(launcher.os, "execv", lambda executable, command: commands.append(command))
    launcher.main()
    return commands


def test_scene_switch_uses_its_own_pose_and_collision(monkeypatch):
    commands = launch(monkeypatch, "--scene", "jingzhang_new", "--dry-run")
    command = commands[0]
    row = json.loads(command[command.index("--metadata") + 1])
    assert row["scene"].endswith("/jingzhang_new/jingzhang_new.usd")
    config = load_experiment_config(ROOT / "configs/experiments/isaac-tasks-codex.json")
    task, arm = prepare(config, row)
    defaults = json.loads(arm["_benchmark_process_environment"]["HAB_MCP_INIT_DEFAULTS_JSON"])
    assert defaults["start_position"] == row["spawn"]["position"]
    assert defaults["scene"] == task.scene == row["scene"]
    assert defaults["sensor_height"] == 1.5
    assert config["isaac_collision_mesh"] == "/World/collision_static_collider/collision_mesh/mesh"
    assert config["isaac_evaluation_file"] is None


def test_scene_batch_selects_one_inspection_per_scene(monkeypatch):
    command = launch(monkeypatch, "--batch", "--scenes", "all", "--dry-run")[0]
    assert command[3] == "run"
    ids = command[command.index("--task-ids") + 1].split(",")
    assert len(ids) == 8 and len(set(ids)) == 8
    assert "three-mcdonalds-cake" not in ids
    assert "three_floor-inspect" in ids
    assert "--run-tag" in command
    assert command[-1] == "--dry-run"


def test_batch_respects_custom_catalog_and_explicit_run_tag(tmp_path, monkeypatch):
    catalog = tmp_path / "tasks.json"
    catalog.write_text(json.dumps({"instructions": [
        {"task_id": key, "slug": key, "text": key, "scene_id": "test"}
        for key in ("test-inspect", "test-other")]}))
    command = launch(monkeypatch, "--task-file", str(catalog), "--batch", "--scene", "test",
                     "--task-ids", "test-other", "--run-tag=repeat", "--reps", "2")[0]
    assert command[command.index("--instructions") + 1] == str(catalog)
    assert command[command.index("--task-ids") + 1] == "test-other"
    assert "--run-tag" not in command
    assert "--run-tag=repeat" in command


@pytest.mark.parametrize("args", [
    ["--scene", "unknown"], ["--scenes", "all"], ["--task-ids", "three-inspect"],
    ["--batch", "--scenes", ","], ["--scene", "park", "--task-id", "three-sanyusanshan"],
    ["--batch", "--slug", "same"], ["--batch", "--scenes", "school,typo"],
])
def test_invalid_selection_never_starts_navigation(monkeypatch, args):
    monkeypatch.setattr(sys, "argv", ["run_isaac_task.py", *args])
    monkeypatch.setattr(launcher.os, "execv", lambda *args: pytest.fail("invalid selection launched"))
    with pytest.raises(SystemExit) as error:
        launcher.main()
    assert error.value.code == 2


def test_scene_listing_never_starts_navigation(monkeypatch, capsys):
    assert launch(monkeypatch, "--list-scenes") == []
    assert "school.usda" in capsys.readouterr().out


def test_invalid_collision_prim_path_rejected():
    config = load_experiment_config(ROOT / "configs/experiments/isaac-tasks-codex.json")
    with pytest.raises(ValueError, match="isaac_collision_mesh"):
        prepare(config, {"task_id": "bad", "text": "Inspect", "isaac_collision_mesh": "relative"})


def test_bridge_binds_collision_per_episode_and_clears_stale_override(tmp_path, monkeypatch):
    from supernav.backends.isaac import bridge_lifecycle as bridge

    environments = []

    class Probe:
        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def connect_ex(self, address):
            return 1

    class Process:
        def poll(self):
            return None

        def terminate(self):
            pass

        def wait(self, **kwargs):
            return 0

    def popen(command, **kwargs):
        environments.append(kwargs["env"])
        return Process()

    monkeypatch.setattr(bridge.socket, "socket", lambda: Probe())
    monkeypatch.setattr(bridge.subprocess, "Popen", popen)
    monkeypatch.setattr(bridge.urllib.request, "build_opener", lambda *args: SimpleNamespace(
        open=lambda *args, **kwargs: io.BytesIO(b'{"ok": true}')))
    monkeypatch.setenv("SUPERNAV_ISAAC_COLLISION_MESH", "/stale/mesh")
    for collision in ("/World/CollisionMesh", None):
        config = {"bridge": {"per_episode": True}, "isaac_collision_mesh": collision}
        with bridge.episode_bridge(root=ROOT, config=config, port=18912,
                                   log_path=tmp_path / "bridge.log", dry_run=False):
            pass
    assert environments[0]["SUPERNAV_ISAAC_COLLISION_MESH"] == "/World/CollisionMesh"
    assert "SUPERNAV_ISAAC_COLLISION_MESH" not in environments[1]
