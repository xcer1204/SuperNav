"""CUDA collision-mesh queries. Imported only after Isaac starts Warp."""
import numpy as np
import warp as wp


@wp.kernel
def _depth(mesh: wp.uint64, origin: wp.vec3, right: wp.vec3, up: wp.vec3,
           forward: wp.vec3, width: int, height: int, focal: float,
           output: wp.array(dtype=float)):
    i = wp.tid()
    x = float(i % width) - float(width - 1) * 0.5
    y = float(i // width) - float(height - 1) * 0.5
    ray = forward + right * (x / focal) - up * (y / focal)
    query = wp.mesh_query_ray(mesh, origin, wp.normalize(ray), 200.0)
    if query.result:
        output[i] = query.t / wp.length(ray)
    else:
        output[i] = 0.0


@wp.kernel
def _ray(mesh: wp.uint64, origin: wp.vec3, direction: wp.vec3, limit: float,
         output: wp.array(dtype=float)):
    query = wp.mesh_query_ray(mesh, origin, wp.normalize(direction), limit)
    if query.result:
        output[0] = query.t
    else:
        output[0] = -1.0


class CollisionQueries:
    def __init__(self, points, indices, device="cuda:0"):
        self.device = device
        self.mesh = wp.Mesh(points=wp.array(points, dtype=wp.vec3, device=device),
                            indices=wp.array(indices, dtype=wp.int32, device=device))

    def depth(self, origin, right, up, forward, width, height, hfov):
        focal = width / (2 * np.tan(np.radians(hfov) / 2))
        output = wp.zeros(width * height, dtype=float, device=self.device)
        wp.launch(_depth, width * height,
                  [self.mesh.id, wp.vec3(*origin), wp.vec3(*right), wp.vec3(*up),
                   wp.vec3(*forward), width, height, float(focal), output], device=self.device)
        return output.numpy().reshape(height, width)

    def ray(self, origin, direction, limit):
        output = wp.zeros(1, dtype=float, device=self.device)
        wp.launch(_ray, 1, [self.mesh.id, wp.vec3(*origin), wp.vec3(*direction),
                           float(limit), output], device=self.device)
        distance = float(output.numpy()[0])
        return [] if distance < 0 else [distance]
