"""Local, offline top-down annotation UI. No simulator or model is started."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from supernav.backends.isaac.evaluation import scene_digest, template, validate_regions


def camera_basis(metadata):
    if metadata.get("projection") != "orthographic":
        raise ValueError("An orthographic snapshot and its camera metadata are required")
    def unit(v):
        length = math.sqrt(sum(x*x for x in v))
        if length < 1e-8:
            raise ValueError("Degenerate camera basis")
        return [x/length for x in v]
    forward = unit([b-a for a, b in zip(metadata["camera_eye"], metadata["camera_target"])])
    right = unit([forward[1], -forward[0], 0])
    up = unit([right[1]*forward[2], -right[0]*forward[2], right[0]*forward[1]-right[1]*forward[0]])
    return forward, right, up


def pixel_to_nav(metadata, pixel, height):
    forward, right, up = camera_basis(metadata)
    width, image_height = metadata["resolution"]
    horizontal = (pixel[0]/width - 0.5)*metadata["view_width_m"]
    vertical = (0.5 - pixel[1]/image_height)*metadata["view_height_m"]
    plane = [metadata["camera_target"][i] + horizontal*right[i] + vertical*up[i] for i in range(3)]
    distance = (height-plane[2])/forward[2]
    world = [plane[i]+distance*forward[i] for i in range(3)]
    return [world[0], world[2], -world[1]]


def make_server(*, port, regions_path, image_path, metadata_path, scene, task_id):
    metadata = json.loads(metadata_path.read_text())
    camera_basis(metadata)
    html = Path(__file__).with_name("annotation.html").read_bytes()
    image_data = image_path.read_bytes()
    current_hash = scene_digest(scene)
    if not regions_path.exists():
        regions_path.parent.mkdir(parents=True, exist_ok=True)
        regions_path.write_text(json.dumps(template(scene, task_id), ensure_ascii=False, indent=2) + "\n")

    class Handler(BaseHTTPRequestHandler):
        def send(self, status, body, content_type="application/json; charset=utf-8"):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self.send(200, html, "text/html; charset=utf-8")
            elif self.path == "/map.png":
                self.send(200, image_data, "image/png")
            elif self.path == "/state":
                self.send(200, {"regions": json.loads(regions_path.read_text()),
                                "camera": metadata, "file": str(regions_path),
                                "scene_matches": json.loads(regions_path.read_text()).get("scene_sha256") == current_hash})
            else:
                self.send(404, {"error": "Not found"})

        def do_POST(self):
            # Only the same local page may save to this one configured file.
            origin = self.headers.get("Origin")
            expected = f"http://{self.headers.get('Host', '')}"
            if origin and origin != expected:
                self.send(403, {"error": "Origin mismatch"})
                return
            if urlparse(expected).hostname not in {"localhost", "127.0.0.1"}:
                self.send(403, {"error": "Local host required"})
                return
            if self.path != "/save":
                self.send(404, {"error": "Not found"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 65536:
                    raise ValueError("Invalid body size")
                if "application/json" not in self.headers.get("Content-Type", ""):
                    raise ValueError("Expected JSON")
                document = json.loads(self.rfile.read(length))
                validate_regions(document)
                document.update(status="ready", scene=str(Path(scene).resolve()), scene_sha256=current_hash,
                                task_id=task_id, annotated_at=datetime.now(timezone.utc).isoformat(),
                                annotation_source={"image": str(image_path), "camera": str(metadata_path)})
                temporary = regions_path.with_suffix(".json.tmp")
                temporary.write_text(json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
                temporary.replace(regions_path)
                self.send(200, {"ok": True, "file": str(regions_path)})
            except (ValueError, KeyError, TypeError) as exc:
                self.send(400, {"error": str(exc)})

        def log_message(self, *args):
            pass

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--regions", type=Path, required=True)
    parser.add_argument("--image", type=Path, default=Path("/home/ubuntu/scene/snapshots/three_top_down.png"))
    parser.add_argument("--camera", type=Path, default=Path("/home/ubuntu/scene/snapshots/three_top_down.json"))
    parser.add_argument("--scene", default="/home/ubuntu/scene/three/three.usd")
    parser.add_argument("--task-id", default="three-mcdonalds-cake")
    parser.add_argument("--port", type=int, default=8766)
    args = parser.parse_args()
    server = make_server(port=args.port, regions_path=args.regions.resolve(),
                         image_path=args.image.resolve(), metadata_path=args.camera.resolve(),
                         scene=args.scene, task_id=args.task_id)
    print(f"标注页面：http://127.0.0.1:{server.server_port}\n保存到：{args.regions.resolve()}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
