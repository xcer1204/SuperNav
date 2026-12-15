"""Single-threaded HTTP bridge for Isaac Sim.

Isaac's USD stage and renderer are generally thread-affine, so requests are
handled on the server thread just like the Habitat-GS bridge.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any

from supernav.backends.isaac.adapter import IsaacAdapter
from supernav.runtime.support.audit_token import ensure_audit_token, read_audit_token
from supernav.runtime.support.config import restrict_bind_host_to_loopback


LOGGER = logging.getLogger("supernav.isaac.http")


def _json_default(value: Any) -> Any:
    if hasattr(value, "tolist"):
        return value.tolist()
    if hasattr(value, "item"):
        return value.item()
    return str(value)


def _json_bytes(value: Any) -> bytes:
    return json.dumps(value, ensure_ascii=True, default=_json_default).encode("utf-8")


def build_handler(adapter: IsaacAdapter, idle_timeout_s: float, audit_token: str = ""):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code: int, body: Any) -> None:
            data = _json_bytes(body)
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802
            if self.path != "/healthz":
                self._send(404, {"ok": False, "error": "Not Found"})
                return
            adapter.reap_idle_sessions(idle_timeout_s)
            self._send(200, {"ok": True, "status": "live", **adapter.get_runtime_status()})

        def do_POST(self) -> None:  # noqa: N802
            if self.path != "/v1/request":
                self._send(404, {"ok": False, "error": "Not Found"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                request = json.loads(self.rfile.read(max(length, 0)).decode("utf-8"))
                if not isinstance(request, dict):
                    raise ValueError("JSON body must be an object")
            except (ValueError, json.JSONDecodeError) as exc:
                self._send(400, {"ok": False, "error": str(exc)})
                return
            header_token = self.headers.get("X-Habitat-Audit-Token", "")
            request["_audit_internal_authorized"] = bool(
                audit_token and header_token == audit_token
            )
            adapter.reap_idle_sessions(idle_timeout_s)
            self._send(200, adapter.handle_request(request))

        def log_message(self, format: str, *args: Any) -> None:
            LOGGER.info("%s - %s", self.address_string(), format % args)

    return Handler


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Start the SuperNav Isaac Sim bridge")
    parser.add_argument("--host", default=os.environ.get("SUPERNAV_ISAAC_BRIDGE_HOST", "127.0.0.1"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("SUPERNAV_ISAAC_BRIDGE_PORT", "18912")))
    parser.add_argument("--session-idle-timeout-s", type=float, default=0.0)
    return parser


def main() -> int:
    args = build_parser().parse_args()
    args.host = restrict_bind_host_to_loopback(args.host)
    logging.basicConfig(level=os.environ.get("SUPERNAV_LOG_LEVEL", "INFO"))
    adapter = IsaacAdapter()
    audit_token = read_audit_token(args.host, args.port) or ensure_audit_token(args.host, args.port)
    server = HTTPServer(
        (args.host, args.port),
        build_handler(adapter, args.session_idle_timeout_s, audit_token),
    )
    LOGGER.info("Isaac bridge listening on http://%s:%d", args.host, args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        adapter.close_all()
    return 0


__all__ = ["build_handler", "main"]
