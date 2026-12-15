"""JSON-lines Isaac adapter for local debugging and smoke tests."""

from __future__ import annotations

import argparse
import json
import sys

from supernav.backends.isaac.adapter import IsaacAdapter


def main() -> int:
    parser = argparse.ArgumentParser(description="Start the SuperNav Isaac stdio adapter")
    parser.add_argument("--request-json", default=None)
    args = parser.parse_args()
    adapter = IsaacAdapter()
    try:
        lines = [args.request_json] if args.request_json is not None else sys.stdin
        for raw in lines:
            if not str(raw).strip():
                continue
            try:
                request = json.loads(raw)
                if not isinstance(request, dict):
                    raise ValueError("request must be a JSON object")
                response = adapter.handle_request(request)
            except (ValueError, json.JSONDecodeError) as exc:
                response = {"ok": False, "action": "parse_request", "error": {"type": type(exc).__name__, "message": str(exc)}}
            sys.stdout.write(json.dumps(response, ensure_ascii=True, default=str) + "\n")
            sys.stdout.flush()
    finally:
        adapter.close_all()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
