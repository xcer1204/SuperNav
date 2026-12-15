"""Isaac Go2 driven by the scene package's RobotLab locomotion policy."""
import importlib.util
import math
import os
from pathlib import Path
import sys

import numpy as np

from .go2_path_follower import bearing, follow_path, heading_error
from .scene_runtime import SceneRuntime, to_isaac, to_nav


class Go2Runtime(SceneRuntime):
    driver = None
    controller_name = "Isaac Go2 / RobotLab MoE-CTS"

    def open_scene(self, payload):
        try:
            result = super().open_scene(payload)
        except BaseException:
            self.close_scene(None)
            raise
        return {**result, "controller": self.controller_name}

    def _camera_path(self, direction):
        base = self.driver.CAMERA_PATH
        return base if direction == "front" else f"{base}_{direction}"

    def _create_cameras(self):
        import omni.kit.app
        import omni.replicator.core as rep
        from pxr import UsdGeom

        root = Path(os.environ.get("SUPERNAV_ISAAC_SCENE_ROOT", Path(self.scene).parent.parent))
        package = root / "data/people"
        config = Path(self.scene).with_name("crowd_composition.toml")
        scripts = package / "scripts"
        for directory in (scripts, package / "runtime"):
            if str(directory) not in sys.path:
                sys.path.append(str(directory))
        manager = omni.kit.app.get_app().get_extension_manager()
        manager.set_extension_enabled_immediate("isaacsim.robot.policy.examples", True)
        native = to_isaac(self.position)
        ray_start = native + [0, 0, 0.6]
        hits = self.queries.ray(ray_start, (0, 0, -1), 4)
        if not hits:
            raise ValueError("No collision ground below the Go2 spawn")
        native[2] = ray_start[2] - hits[0] + 0.48
        spec = importlib.util.spec_from_file_location("supernav_scene_go2", scripts / "crowd_go2_controller.py")
        driver = importlib.util.module_from_spec(spec)
        self.speed_scale = float(os.environ.get("SUPERNAV_ISAAC_GO2_SPEED_SCALE", "2.5"))
        if not math.isfinite(self.speed_scale) or self.speed_scale <= 0:
            raise ValueError("SUPERNAV_ISAAC_GO2_SPEED_SCALE must be finite and positive")
        driver.driver_options = dict(position=tuple(native), rotation=(0., 0., 90.-self.heading),
                                     package_root=package, config_path=config, collision_mesh=self.collision_path,
                                     speed_scale=self.speed_scale)
        self.driver = driver
        spec.loader.exec_module(driver)
        camera = self.stage.GetPrimAtPath(driver.CAMERA_PATH)
        # Articulation.get_world_poses() reports Geometry/base, whose authored
        # transform already includes the asset's 0.445 m outer-Xform offset.
        front_mount = np.asarray(UsdGeom.Xformable(camera).GetLocalTransformation()).T
        self.mounts = []
        for i in range(4):
            angle = -math.pi * i / 2
            c, s = math.cos(angle), math.sin(angle)
            yaw = np.eye(4)
            yaw[:2, :2] = [[c, -s], [s, c]]
            self.mounts.append(yaw @ front_mount)
        self.hfov = math.degrees(2 * math.atan(20.955 / (2 * driver.CAMERA_FOCAL_LENGTH_MM)))
        for _ in range(180):
            self._updates()
            if driver.last_reset_error:
                raise RuntimeError(driver.last_reset_error)
            if driver.policy_ready:
                break
        if not driver.policy_ready:
            raise RuntimeError("Go2 physics failed to start")
        driver.timeline.pause()
        self._updates()
        self.fabric = None
        if not self.headless and driver.SimulationManager.is_fabric_enabled():
            import omni.physxfabric
            import omni.usd
            # Rebind the render-stage bridge after pausing the Kit timeline.
            self.fabric = omni.physxfabric.get_physx_fabric_interface()
            self.fabric.detach_stage()
            self.fabric.attach_stage(omni.usd.get_context().get_stage_id())
        self._step_physics(160)
        self._sync()
        self.trace = [self.position.tolist()]
        self.start_position = self.position.copy()
        super()._create_cameras()
        self.camera_params = []
        for product in self.products:
            params = rep.AnnotatorRegistry.get_annotator("camera_params")
            params.attach([product])
            self.camera_params.append(params)
        for op in self.cameras:
            # In paused, manually stepped Kit the USD parent may still contain
            # the spawn pose. Author the measured rigid mount's world transform.
            UsdGeom.Xformable(op.GetAttr().GetPrim()).SetResetXformStack(True)

    def _sync(self):
        state = self.driver.go2s[0].state()
        if state["rotation_world_from_body"] is None:
            raise RuntimeError("Go2 articulation pose is unavailable")
        self.body = state
        self.heading = (90. - math.degrees(state["yaw"])) % 360
        self.position = to_nav(state["position"])
        # Navigation APIs expect a footpoint at mesh height. Horizontal odometry
        # always comes directly from the articulation, even outside the mesh.
        self.position[1] = self._snap(self.position)[1]

    def _camera_poses(self):
        from pxr import Gf
        rotation = np.asarray(self.body["rotation_world_from_body"])
        self.bases = []
        for op, mount in zip(self.cameras, self.mounts):
            eye = np.array(self.body["position"]) + rotation @ mount[:3, 3]
            axes = rotation @ mount[:3, :3]
            world = np.eye(4)
            world[:3, :3] = axes
            world[:3, 3] = eye
            op.Set(Gf.Matrix4d(world.T.tolist()))
            self.bases.append(tuple(to_nav(v) for v in (eye, axes[:, 0], axes[:, 1], -axes[:, 2])))

    def _render(self):
        import omni.replicator.core as rep
        self._sync()
        self._camera_poses()
        for product in self.products:
            product.hydra_texture.set_updates_enabled(True)
        try:
            self._updates(2)
            rep.orchestrator.step(rt_subframes=2, delta_time=0.)
        finally:
            for product in self.products:
                product.hydra_texture.set_updates_enabled(False)
        # Use the renderer's capture-time extrinsics for both collision depth
        # and grounding. PhysX and USD/Fabric may update on different ticks.
        for i, params in enumerate(self.camera_params):
            view = np.asarray(params.get_data()["cameraViewTransform"]).reshape(4, 4)
            world = np.linalg.inv(view)
            self.bases[i] = tuple(to_nav(v) for v in
                                  (world[3, :3], world[0, :3], world[1, :3], -world[2, :3]))

    def front_frame(self):
        self._render()
        origin, right, up, forward = self.bases[0]
        rgb = np.asarray(self.annotators[0].get_data())
        if rgb.shape[:2] != (self.height, self.width):
            raise RuntimeError("Front camera returned no RGB frame")
        return rgb[:, :, :3], (origin, right, up, forward)

    def distance(self, target):
        return float(np.linalg.norm((np.asarray(target) - self.position)[[0, 2]]))

    def _step_physics(self, steps):
        d = self.driver
        manager = d.SimulationManager
        if self.headless:
            manager.step(steps=steps, update_fabric=manager.is_fabric_enabled())
            return
        frame_steps = max(1, round(0.04 / d.PHYSICS_DT))
        for start in range(0, steps, frame_steps):
            manager.step(steps=min(frame_steps, steps - start))
            if self.fabric is not None:
                manager.get_physics_simulation_view().update_articulations_kinematic()
                self.fabric.force_update(0.0, 0.0)
            self._updates()

    def drive(self, command, seconds=0.30):
        d = self.driver
        value = np.asarray(command, dtype=float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError("Invalid Go2 velocity command")
        previous = self.position.copy()
        velocity = value.clip(-1, 1)
        velocity[:2] *= self.speed_scale
        d.keyboard_command.copy_(d.keyboard_command.new_tensor(velocity))
        try:
            self._step_physics(max(1, round(seconds / d.PHYSICS_DT)))
        finally:
            d.keyboard_command.zero_()
        self._sync()
        self.path_length += self.distance(previous)
        self.trace.append(self.position.tolist())
        self.step_count += 1
        if max(abs(self.body["roll"]), abs(self.body["pitch"])) > 0.9:
            raise RuntimeError("Go2 lost its stance")

    def stop(self):
        d = self.driver
        d.keyboard_command.zero_()
        d.smoothed_command.zero_()
        previous = self.position.copy()
        self._step_physics(60)
        self._sync()
        self.path_length += self.distance(previous)
        self.trace.append(self.position.tolist())

    def bearing_error(self, target):
        return heading_error(self.heading, bearing(target - self.position))

    def visible(self, origin, target):
        ray = target - origin
        distance = float(np.linalg.norm(ray))
        hits = self.queries.ray(to_isaac(origin), to_isaac(ray), distance)
        return not hits or hits[0] >= distance - 0.12

    def turn_command(self, error):
        return [0, 0, float(np.clip(-math.radians(error) * 2.0, -1., 1.))]

    def _navigate(self, payload):
        goal = np.asarray(payload["goal"], dtype=float)
        path = self._path(self.position, goal)
        before = self.step_count
        radius = float(payload.get("goal_radius", 0.3))
        try:
            status = "unreachable" if not path else follow_path(
                self, path, goal, radius, min(2000, max(1, int(payload.get("max_steps", 100)))))
        finally:
            self.stop()
        distance = self.distance(goal)
        if status == "reached" and distance > radius:
            status = "en_route"
        return self._result(capture=True, nav_status=status, collided=status == "blocked",
                            distance_to_goal=distance, steps_executed=self.step_count-before)

    def _action(self, payload):
        action = payload.get("action", "move_forward")
        before = self.step_count
        if action in ("turn_left", "turn_right"):
            angle = float(payload.get("angle", payload.get("degrees", 30)))
            desired = self.heading + (angle if action == "turn_right" else -angle)
            try:
                for _ in range(60):
                    error = heading_error(self.heading, desired)
                    if abs(error) < 3.:
                        break
                    self.drive(self.turn_command(error), 0.2)
            finally:
                self.stop()
            reached = abs(heading_error(self.heading, desired)) < 6
        elif action in ("move_forward", "move_backward"):
            distance = float(payload.get("distance", 0.25))
            if not 0 < distance <= 10:
                raise ValueError("Distance must be in (0, 10] meters")
            start = self.position.copy()
            sign = 1 if action == "move_forward" else -1
            try:
                for _ in range(int(distance * 30) + 12):
                    if self.distance(start) >= distance:
                        break
                    self.drive([0.4 * sign, 0, 0], 0.15)
            finally:
                self.stop()
            reached = self.distance(start) >= distance * 0.9
        else:
            raise ValueError(f"Unsupported Go2 action: {action}")
        return self._result(capture=True, action=action, steps_executed=self.step_count-before,
                            collided=not reached, collision=not reached)

    def _result(self, capture=False, **extra):
        self._sync()
        return super()._result(capture=capture, go2_state=self.body, **extra)

    def handle(self, action, payload, session):
        if action in ("set_agent_state", "reset_agent_pose"):
            raise ValueError("Set the Go2 spawn using init_scene")
        if action == "navigate_with_localnav":
            from supernav.methods.localnav.lightnav_executor import navigate
            return navigate(self, session, payload)
        if action in ("get_scene_info", "get_metrics", "get_audit_metrics"):
            return self._result(scene=self.scene, controller=self.controller_name)
        return super().handle(action, payload, session)

    def close_scene(self, session):
        d = self.driver
        if d is not None:
            if hasattr(d, "keyboard_command"):
                d.keyboard_command.zero_()
                d.smoothed_command.zero_()
            if hasattr(d, "physics_callback_id"):
                d.SimulationManager.deregister_callback(d.physics_callback_id)
                d.timeline_subscription = None
            if hasattr(d, "timeline"):
                d.timeline.stop()
                self._updates()
            self.driver = None
        for params, product in zip(getattr(self, "camera_params", ()), self.products):
            params.detach([product])
        self.camera_params = []
        super().close_scene(session)


def create_runtime(config=None):
    return Go2Runtime(config)
