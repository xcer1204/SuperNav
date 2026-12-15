"""Real Isaac Sim 6 runtime for static Gaussian scenes with collision NavMesh.

The navigation body is kinematic, not a locomotion-policy-controlled robot.
USD edits are confined to the session layer; source assets are never saved.
Protocol coordinates are Y-up meters: Isaac (x,y,z) -> (x,z,-y).
"""
from __future__ import annotations

import atexit
import math
import os
from pathlib import Path
import uuid

import numpy as np

DEFAULT_SCENE = "/home/ubuntu/scene/three/three.usd"


def to_nav(value):
    x, y, z = map(float, value)
    return np.array([x, z, -y], dtype=np.float64)


def to_isaac(value):
    x, y, z = map(float, value)
    return np.array([x, -z, y], dtype=np.float64)


class SceneRuntime:
    def __init__(self, config=None):
        self.config = config or {}
        self.headless = os.environ.get("SUPERNAV_ISAAC_HEADLESS", "1") != "0"
        self.app = None
        self.stage = None
        self.products = []
        self.annotators = []
        self.closed = True
        atexit.register(self.shutdown)

    def _boot(self):
        if self.app is not None:
            return
        import isaacsim
        from isaacsim import SimulationApp

        experience = Path(isaacsim.__file__).parent / "apps/isaacsim.exp.base.python.kit"
        self.app = SimulationApp({
            "headless": self.headless,
            "width": 640, "height": 480, "renderer": "RaytracedLighting",
            "anti_aliasing": 2, "limit_cpu_threads": 16,
            "extra_args": ["--/UJITSO/geometry=false", "--/rtx-transient/dlssg/enabled=false"],
        }, experience=str(experience))
        import carb
        import omni.kit.app
        manager = omni.kit.app.get_app().get_extension_manager()
        manager.set_extension_enabled_immediate("omni.anim.navigation.core", True)
        carb.settings.get_settings().set_bool(
            "/exts/omni.anim.navigation.core/navMesh/config/autoRebakeOnChanges", False)
        carb.settings.get_settings().set_bool("/rtx-transient/post/aa/limitedOps", False)
        carb.settings.get_settings().set_int("/rtx/post/aa/op", 2)
        self._updates(5)

    def _updates(self, count=1):
        for _ in range(count):
            self.app.update()

    def open_scene(self, payload):
        from PIL import Image  # Fail before starting Kit if basic dependencies are absent.
        del Image
        scene = Path(payload.get("scene") or DEFAULT_SCENE).expanduser().resolve()
        if scene.is_dir():
            scene = scene / f"{scene.name}.usd"
        if not scene.is_file():
            raise FileNotFoundError(scene)
        self._boot()
        if not self.closed:
            self.close_scene(None)
        import omni.usd
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        if not omni.usd.get_context().open_stage(str(scene)):
            raise RuntimeError(f"Could not open {scene}")
        self.stage = omni.usd.get_context().get_stage()
        if UsdGeom.GetStageUpAxis(self.stage) != "Z" or not math.isclose(UsdGeom.GetStageMetersPerUnit(self.stage), 1):
            raise ValueError("This driver requires a Z-up, meter-scale USD stage")
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        collision_path = str(payload.get("collision_mesh") or os.environ.get(
            "SUPERNAV_ISAAC_COLLISION_MESH") or "/World/collision/CollisionMesh")
        self.collision_path = collision_path
        collision = self.stage.GetPrimAtPath(collision_path)
        if not collision or not collision.IsA(UsdGeom.Mesh):
            raise ValueError(f"Collision mesh missing: {collision_path}")
        # The baker requires visible, default-purpose geometry. Keep the GUI
        # on an empty loading view until baking is finished and mesh is hidden.
        from omni.kit.viewport.utility import get_active_viewport
        loading_camera = UsdGeom.Camera.Define(self.stage, "/SuperNavLoadingCamera")
        loading_camera.CreateClippingRangeAttr().Set(Gf.Vec2f(0.1, 1.0))
        loading_camera.AddTransformOp().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(0, 0, 1e6)))
        self.viewport = get_active_viewport()
        if self.viewport is not None:
            self.viewport.camera_path = "/SuperNavLoadingCamera"
        parent = collision
        while parent and not parent.IsPseudoRoot():
            UsdGeom.Imageable(parent).MakeVisible()
            parent = parent.GetParent()
        UsdPhysics.CollisionAPI.Apply(collision).CreateCollisionEnabledAttr().Set(True)
        sensors = {**payload, **(payload.get("sensor") or {})}
        self.width = int(sensors.get("width", 640))
        self.height = int(sensors.get("height", 480))
        self.hfov = float(sensors.get("hfov", 90))
        self.eye_height = float(sensors.get("sensor_height", 1.25))
        self.radius = float(payload.get("agent_radius", 0.3))
        self.body_height = float(payload.get("agent_height", 1.5))
        if not (64 <= self.width <= 2048 and 64 <= self.height <= 2048 and 10 < self.hfov < 150
                and self.radius > 0 and self.eye_height > 0 and self.body_height > 0):
            raise ValueError("Invalid sensor or navigation-body dimensions")
        self._updates(5)
        import omni.anim.navigation.core as nav
        if scene.stem == "three":
            # The authored Include only covers a small courtyard. Match the
            # main scene's documented bounds without editing its source layer.
            include = self.stage.GetPrimAtPath("/World/NavmeshIn/NavMeshVolume")
            if not include:
                raise ValueError("three scene has no expected NavMesh Include volume")
            include.GetAttribute("xformOp:translate").Set(Gf.Vec3d(-5.75, 29.75, 2.0))
            include.GetAttribute("xformOp:scale").Set(Gf.Vec3f(285.5, 364.5, 12.0))
            self._updates(3)
        self.nav_interface = nav.acquire_interface()
        if not self.nav_interface.start_navmesh_baking_and_wait():
            raise RuntimeError("Isaac NavMesh bake failed")
        self.navmesh = self.nav_interface.get_navmesh()
        if self.navmesh is None:
            raise RuntimeError("NavMesh bake returned no query mesh")
        self.agent = nav.NavAgentDesc(radius=self.radius,
                                     height=max(self.body_height, self.navmesh.get_agent_min_height()),
                                     collision_gap=0.02)
        mesh = UsdGeom.Mesh(collision)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        matrix = np.asarray(UsdGeom.Xformable(collision).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        points = (np.c_[points, np.ones(len(points))] @ matrix)[:, :3].astype(np.float32)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int32)
        if not np.all(counts == 3):
            raise ValueError("Collision mesh must be triangulated")
        from supernav.backends.isaac.raycast import CollisionQueries
        self.queries = CollisionQueries(points, indices)
        corner_a, corner_b = to_nav(points.min(axis=0)), to_nav(points.max(axis=0))
        self.bounds = {"min": np.minimum(corner_a, corner_b).tolist(),
                       "max": np.maximum(corner_a, corner_b).tolist()}
        UsdGeom.Imageable(collision).MakeInvisible()
        for prim in self.stage.Traverse():
            if prim.GetTypeName() == "NavMeshVolume":
                UsdGeom.Imageable(prim).MakeInvisible()
        self.scene = str(scene)
        self.session_id = uuid.uuid4().hex
        self.output = Path(payload.get("output_dir") or os.environ.get(
            "SUPERNAV_ISAAC_OUTPUT_DIR", "data/runs/isaac-artifacts")).expanduser().resolve() / self.session_id
        self.output.mkdir(parents=True, exist_ok=True)
        self.step_count = 0
        self.path_length = 0.0
        self.heading = 0.0
        self.pitch = 0.0
        self.capture_seq = 0
        self.last_images = []
        self.position = self._spawn(payload)
        self.start_position = self.position.copy()
        self.trace = [self.position.tolist()]
        self.closed = False
        self._create_cameras()
        if self.viewport is not None:
            if self.headless:
                self.viewport.camera_path = self._camera_path("front")
            else:
                import carb
                from omni.kit.viewport.utility.camera_state import ViewportCameraState
                hud = f"/persistent/app/viewport/{self.viewport.id}/hud"
                settings = carb.settings.get_settings()
                settings.set_bool(f"{hud}/visible", True)
                settings.set_bool(f"{hud}/renderFPS/visible", True)
                self.viewport.camera_path = "/OmniverseKit_Persp"
                camera = ViewportCameraState("/OmniverseKit_Persp", self.viewport)
                yaw = math.radians(self.heading)
                forward = np.array([math.sin(yaw), math.cos(yaw), 0.0])
                target = to_isaac(self.position) + [0, 0, 0.45]
                eye = target - 3 * forward + [0, 0, 1.3]
                camera.set_position_world(Gf.Vec3d(*eye), False)
                camera.set_target_world(Gf.Vec3d(*target), True)
        self.stage.RemovePrim("/SuperNavLoadingCamera")
        self._updates(45)
        return {"session_id": self.session_id, "is_gaussian": True, "mapless": False,
                "coordinate_system": "Y-up meters; Isaac (x,y,z) -> (x,z,-y)",
                "controller": "navmesh-constrained kinematic body", **self._result(capture=True)}

    def _spawn(self, payload):
        spawn = payload.get("spawn") or {}
        value = (spawn.get("position") or spawn.get("start_position")
                 or payload.get("start_position") or payload.get("position"))
        native = spawn.get("isaac_position") or payload.get("isaac_position")
        if native is not None:
            value = to_nav(native)
        if value is None:
            # Known walkable street start from the scene's existing benchmark.
            value = to_nav([-49.0, 20.0, -1.3]) if Path(self.scene).stem == "three" else None
        if value is None:
            raise ValueError("A spawn position is required for non-three scenes")
        position = self._snap(value)
        if np.linalg.norm(position - value) > 3:
            raise ValueError(f"Spawn is too far from NavMesh: {value} -> {position}")
        rotation = spawn.get("rotation") or spawn.get("start_rotation") or payload.get("start_rotation")
        if rotation is not None:
            x, y, z, w = map(float, rotation)
            self.heading = math.degrees(math.atan2(-2 * (x*z + w*y), 1 - 2 * (x*x + y*y)))
        else:
            self.heading = float(spawn.get("yaw", payload.get("yaw", 0)))
        return position

    def _snap(self, point):
        result = self.navmesh.query_closest_point(target=tuple(to_isaac(point)), agent=self.agent)
        if result is None or result[0] is None:
            raise ValueError("No navigable point near requested position")
        return to_nav(result[0])

    def _path(self, start, end):
        a, b = self._snap(start), self._snap(end)
        if np.linalg.norm(a - start) > 0.3 or np.linalg.norm(b - end) > 0.3:
            return None
        path = self.navmesh.query_shortest_path(start_pos=tuple(to_isaac(a)),
                                               end_pos=tuple(to_isaac(b)), agent=self.agent)
        if path is None:
            return None
        points = [to_nav(p) for p in path.get_points()]
        if not points or np.linalg.norm(points[-1] - b) > 0.3:
            return None
        return points

    def _camera_path(self, direction):
        return f"/World/SuperNavCamera_{direction}"

    def _create_cameras(self):
        from pxr import UsdGeom, Gf
        import omni.replicator.core as rep
        # The outdoor environment splats sit hundreds to thousands of meters from the cameras.
        environment = self.stage.GetPrimAtPath("/World/environment")
        far_clip_m = 5000 if environment and environment.GetTypeName() == "ParticleField3DGaussianSplat" else 200
        clipping_range = Gf.Vec2f(0.05, far_clip_m)
        self.cameras = []
        for direction in ("front", "right", "back", "left"):
            path = self._camera_path(direction)
            camera = UsdGeom.Camera.Define(self.stage, path)
            camera.CreateHorizontalApertureAttr().Set(20.955)
            camera.CreateVerticalApertureAttr().Set(20.955 * self.height / self.width)
            camera.CreateFocalLengthAttr().Set(20.955 / (2 * math.tan(math.radians(self.hfov) / 2)))
            camera.CreateClippingRangeAttr().Set(clipping_range)
            op = camera.MakeMatrixXform()
            product = rep.create.render_product(path, (self.width, self.height))
            annotator = rep.AnnotatorRegistry.get_annotator("rgb")
            annotator.attach([product])
            self.products.append(product)
            self.annotators.append(annotator)
            self.cameras.append(op)
        self._camera_poses()

    def _camera_poses(self):
        from pxr import Gf
        self.bases = []
        origin = self.position + [0, self.eye_height, 0]
        for index, op in enumerate(self.cameras):
            angle = math.radians(self.heading + index * 90)
            pitch = math.radians(self.pitch)
            forward = np.array([math.sin(angle)*math.cos(pitch), math.sin(pitch), -math.cos(angle)*math.cos(pitch)])
            right = np.array([math.cos(angle), 0, math.sin(angle)])
            up = np.cross(right, forward)
            eye = to_isaac(origin)
            op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*(eye + to_isaac(forward))),
                                        Gf.Vec3d(*to_isaac(up))).GetInverse())
            self.bases.append((origin.copy(), right, up, forward))

    def _render(self):
        import omni.replicator.core as rep
        self._camera_poses()
        self._updates(3)
        rep.orchestrator.step(rt_subframes=4)

    def _capture(self):
        from PIL import Image
        self._render()
        images = []
        self.capture_seq += 1
        for i, direction in enumerate(("front", "right", "back", "left")):
            rgb = np.asarray(self.annotators[i].get_data())
            if rgb.shape[:2] != (self.height, self.width) or not rgb.size:
                raise RuntimeError(f"Camera {direction} returned no RGB frame")
            path = self.output / f"{self.capture_seq:05d}_{direction}.png"
            Image.fromarray(rgb[:, :, :3]).save(path)
            origin, right, up, forward = self.bases[i]
            depth = self.queries.depth(*(to_isaac(v) for v in (origin, right, up, forward)),
                                       self.width, self.height, self.hfov)
            images.append({"path": str(path), "direction": direction,
                           "width": self.width, "height": self.height, "hfov": self.hfov,
                           "camera_position": origin.tolist(), "camera_right": right.tolist(),
                           "camera_up": up.tolist(), "camera_forward": forward.tolist(), "depth": depth})
        self.last_images = images
        return images

    def _result(self, capture=False, **extra):
        angle = math.radians(self.heading)
        state = {"position": self.position.tolist(),
                 "rotation": [0, -math.sin(angle/2), 0, math.cos(angle/2)],
                 "forward": [math.sin(angle), 0, -math.cos(angle)], "heading_degrees": self.heading}
        result = {"agent_state": state, "step_count": self.step_count,
                  "path_length_m": self.path_length, "trajectory_points": list(self.trace), **extra}
        if capture:
            result["panorama_images"] = self._capture()
        return result

    def _commit(self, position):
        distance = float(np.linalg.norm(position - self.position))
        self.path_length += distance
        self.position = np.asarray(position, dtype=float)
        self.step_count += 1
        self.trace.append(self.position.tolist())
        self._camera_poses()
        self._updates(1)

    def _navigate(self, payload):
        goal = np.asarray(payload["goal"], dtype=float)
        path = self._path(self.position, goal)
        before = self.step_count
        radius = float(payload.get("goal_radius", 0.3))
        max_steps = min(2000, max(1, int(payload.get("max_steps", 100))))
        if path is None:
            return self._result(capture=True, nav_status="unreachable", steps_executed=0, collided=False)
        for endpoint in path[1:]:
            while np.linalg.norm(endpoint - self.position) > 1e-5:
                if self.step_count - before >= max_steps or np.linalg.norm(goal - self.position) <= radius:
                    break
                delta = endpoint - self.position
                distance = float(np.linalg.norm(delta))
                self.heading = math.degrees(math.atan2(delta[0], -delta[2]))
                self._commit(self.position + delta * min(0.25 / distance, 1))
            if self.step_count - before >= max_steps or np.linalg.norm(goal - self.position) <= radius:
                break
        reached = np.linalg.norm(goal - self.position) <= radius
        return self._result(capture=True, nav_status="reached" if reached else "en_route",
                            steps_executed=self.step_count-before, collided=False,
                            distance_to_goal=float(np.linalg.norm(goal-self.position)))

    def _action(self, payload):
        action = str(payload.get("action", "move_forward"))
        before = self.step_count
        collided = False
        if action in ("turn_left", "turn_right"):
            self.heading += (-1 if action == "turn_left" else 1) * float(payload.get("angle", payload.get("degrees", 30)))
            self._commit(self.position.copy())
        elif action in ("look_up", "look_down"):
            self.pitch = float(np.clip(self.pitch + (1 if action == "look_up" else -1)*10, -60, 60))
            self._commit(self.position.copy())
        elif action in ("move_forward", "move_backward"):
            distance = float(payload.get("distance", 0.25))
            if not 0 < distance <= 10:
                raise ValueError("Movement distance must be in (0,10] meters")
            angle = math.radians(self.heading)
            direction = np.array([math.sin(angle), 0, -math.cos(angle)]) * (1 if action == "move_forward" else -1)
            for _ in range(int(math.ceil(distance / 0.1))):
                step = min(distance, 0.1)
                proposed = self.position + direction*step
                snapped = self._snap(proposed)
                route = self._path(self.position, snapped)
                length = math.inf if route is None else sum(np.linalg.norm(b-a) for a,b in zip(route, route[1:]))
                if np.linalg.norm((snapped-proposed)[[0,2]]) > 0.04 or length > step*1.5+0.02:
                    collided = True
                    break
                self._commit(snapped)
                distance -= step
        else:
            raise ValueError(f"Unsupported primitive action: {action}")
        return self._result(capture=True, action=action, steps_executed=self.step_count-before,
                            collided=collided, collision=collided)

    def handle(self, action, payload, session):
        if self.closed:
            raise RuntimeError("No scene is open")
        if action == "pathfinder_is_loaded":
            return self.navmesh is not None
        if action == "snap_point":
            return {"point": self._snap(payload["point"]).tolist()}
        if action == "is_navigable":
            point = np.asarray(payload["point"], dtype=float)
            try:
                valid = np.linalg.norm(self._snap(point)-point) < 0.1
            except ValueError:
                valid = False
            return {"is_navigable": bool(valid)}
        if action == "find_shortest_path":
            path = self._path(payload["start"], payload["end"])
            return {"reachable": path is not None, "points": [] if path is None else [p.tolist() for p in path],
                    "geodesic_distance": None if path is None else float(sum(np.linalg.norm(b-a) for a,b in zip(path,path[1:])))}
        if action == "cast_ray":
            return {"distances": self.queries.ray(to_isaac(payload["origin"]), to_isaac(payload["direction"]), payload.get("max_distance",200))}
        if action == "get_bounds":
            return self.bounds
        if action == "seed":
            self.nav_interface.set_random_seed("supernav", int(payload["seed"]))
            return {}
        if action == "sample_navigable_point":
            point = self.navmesh.query_random_point(agent=self.agent)
            if point is None:
                raise RuntimeError("No random navigable point")
            return {"point": to_nav(point).tolist()}
        if action in ("get_panorama", "get_observation", "get_visuals"):
            return self._result(capture=True)
        if action == "navigate_step":
            return self._navigate(payload)
        if action in ("step_action", "step_and_capture"):
            return self._action(payload)
        if action in ("get_scene_info", "get_metrics", "get_audit_metrics"):
            return self._result(scene=self.scene, controller="navmesh-constrained kinematic body")
        if action in ("set_agent_state", "reset_agent_pose"):
            position = payload.get("position", self.start_position)
            self.position = self._snap(position)
            self.heading = float(payload.get("yaw", self.heading))
            if payload.get("rotation") is not None:
                x,y,z,w = map(float,payload["rotation"])
                self.heading = math.degrees(math.atan2(-2*(x*z+w*y),1-2*(x*x+y*y)))
            self.trace = [self.position.tolist()]
            return self._result(capture=True)
        if action == "publish_live_overlay":
            return {}
        if action == "get_collision_profile":
            return {"agent_radius": self.radius, "agent_height": self.body_height, "mode": "navmesh"}
        if action == "get_scene_graph":
            return {"available": False, "reason": "No semantic ground-truth scene graph is exposed"}
        raise NotImplementedError(f"Isaac scene runtime action not implemented: {action}")

    def close_scene(self, session):
        if self.closed:
            return
        for annotator, product in zip(self.annotators, self.products):
            annotator.detach([product])
            product.destroy()
        self.annotators.clear()
        self.products.clear()
        self.last_images = []
        self.queries = None
        self.navmesh = None
        self.closed = True

    def shutdown(self):
        if self.app is not None:
            self.close_scene(None)
            self.app.close()
            self.app = None


def create_runtime(config=None):
    return SceneRuntime(config)
