"""SuperNav experiment bindings for an Isaac Sim scene driver."""

from __future__ import annotations

from pathlib import Path
import json
import shutil
from typing import Any

from supernav.backends.habitat.experiment import HabitatBackend
from supernav.backends.isaac.bridge_lifecycle import episode_bridge
from supernav.backends.isaac.config import build_mcp_spec
from supernav.methods.navigation.prompts import build_prompt


class IsaacBackend(HabitatBackend):
    """Reuse SuperNav's task/evidence pipeline with an Isaac bridge."""

    name = "isaac"
    default_port = 18912

    def prepare_task(self, config, args, arm, root):
        from supernav.backends.habitat.experiment import _arg_mapping

        metadata = _arg_mapping(args, "metadata")
        collision_mesh = metadata.get("isaac_collision_mesh", config.get("isaac_collision_mesh"))
        if collision_mesh is not None and (
            not isinstance(collision_mesh, str) or not collision_mesh.startswith("/")
        ):
            raise ValueError("isaac_collision_mesh must be an absolute USD prim path or null")
        config["isaac_collision_mesh"] = collision_mesh
        if "isaac_evaluation_file" in metadata:
            path = metadata["isaac_evaluation_file"]
            if path is not None and (not isinstance(path, str) or not path.strip()):
                raise ValueError("isaac_evaluation_file must be a nonempty path or null")
            config["isaac_evaluation_file"] = path
        elif config.get("isaac_auto_task_profile"):
            # A catalog task without annotations must not inherit another task's regions.
            config["isaac_evaluation_file"] = None
        if config.get("isaac_auto_task_profile"):
            multi = bool(metadata.get("targets"))
            config["benchmark_profile"] = "global_task"
            profile = "multi_global_task" if multi else "global_task"
            config["prompts_dir"] = f"configs/benchmarks/{profile}/prompts"
            learned = config.get("isaac_local_executor") == "lightnav"
            base_skill = "global-navigation-learned-executor" if learned else "global-navigation-geo-based-executor"
            local_skill = "localnav-pointnav" if learned else "localnav-pointnav-geo-based-executor"
            movement_tools = (["hab_local_navigate", "hab_localnav_status", "hab_localnav_stop"]
                              if learned else ["hab_visual_point_navigate"])
            arm["skill_mode"] = "native"
            arm["movement"] = "localnav" if learned else "visual_point"
            arm["skill_name"] = f"multi-{base_skill}" if multi else base_skill
            arm["skill_names"] = ([f"multi-{base_skill}"] if multi else []) + [
                base_skill, local_skill]
            arm["tool_whitelist"] = ["hab_init_scene", "hab_turn", *movement_tools,
                                     *(["hab_nav_goals"] if multi else []), "hab_close_session"]
            arm.setdefault("environment", {})["SUPERNAV_NAV_GOALS_ENFORCE_ORDER"] = "1"
        return super().prepare_task(config, args, arm, root)

    def validate_config(self, config: dict, arm: dict) -> None:
        from supernav.runtime.mcp import validate_mcp_config
        from supernav.backends.isaac.config import task_profile_environment

        validate_mcp_config(config.get("mcp") or {})
        task_profile_environment(config, arm)

    def configure_agent(self, config: dict, arm: dict, task: Any, root: Path, run_dir: Path) -> None:
        # Keep captures and audit sidecars together, outside the agent project.
        config["visuals_root"] = str((run_dir / "artifacts").resolve())
        config.setdefault("mcp", {}).setdefault("environment", {})["NAV_ARTIFACTS_DIR"] = config["visuals_root"]
        if config.get("isaac_evaluation_file"):
            from supernav.backends.isaac.evaluation import scene_digest, validate_regions
            from supernav.paths import resolve_asset_path

            config["isaac_scene_sha256"] = scene_digest(task.scene)
            source = resolve_asset_path(config["isaac_evaluation_file"], base=root)
            if source and source.is_file():
                regions = json.loads(source.read_text(encoding="utf-8"))
                if regions.get("status") == "ready":
                    validate_regions(regions)
                    if (regions.get("scene_sha256") != config["isaac_scene_sha256"]
                            or regions.get("scene") != str(Path(task.scene).resolve())
                            or regions.get("task_id") != task.task_id):
                        raise ValueError("Isaac annotations do not match this scene/task; reopen the annotation tool")
                shutil.copyfile(source, run_dir / "isaac_regions.json")
        build_mcp_spec(workspace_root=root, config=config, arm_cfg=arm)

    def collect(self, *, config, root, run_dir, task, args, result, events, session):
        metrics = super().collect(config=config, root=root, run_dir=run_dir, task=task,
                                  args=args, result=result, events=events, session=session)
        session_id = metrics.get("session_id")
        if session_id:
            source = Path(config["visuals_root"]) / f"{session_id}.trajectory.json"
            if source.is_file():
                shutil.copyfile(source, run_dir / "trajectory.json")
        if config.get("isaac_evaluation_file"):
            from supernav.backends.isaac.evaluation import score_run

            report = score_run(run_dir)
            (run_dir / "isaac_geometry_score.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            metrics["isaac_geometry"] = report
            metrics["independent_success"] = (
                bool(report["success"] and result.returncode == 0 and metrics.get("success"))
                if report["success"] is not None else None
            )
            metrics["independent_success_semantics"] = "agent_achieved_and_process_ok_and_annotated_geometry_passed"
        return metrics

    def prompt(self, *, task: Any, **kwargs: Any) -> str:
        prompt = build_prompt(instruction=task.instruction, scene=task.scene,
                              scene_dataset_config_file=task.scene_config,
                              spawn=task.spawn, **kwargs)
        return prompt.replace("habitat-gs", "isaac-sim").replace("Habitat-GS", "Isaac Sim")

    def episode(self, *, root: Path, config: dict, task: Any, run_dir: Path, dry_run: bool, live_context: dict):
        return episode_bridge(
            root=root,
            config=config,
            port=int(config.get("bridge", {}).get("port", self.default_port)),
            log_path=run_dir.parent / "_bridge_logs" / f"{run_dir.name}.log",
            dry_run=dry_run,
            live_context=live_context,
        )


__all__ = ["IsaacBackend"]
