"""Compare relay wire APIs using a key from the environment, never argv."""
import json
import os
import urllib.error
import urllib.request


def main():
    token = os.environ.get("SUPERNAV_RELAY_API_KEY", "").strip()
    if not token:
        raise SystemExit("请先在本机终端设置并 export SUPERNAV_RELAY_API_KEY；不要把 Key 发到聊天中。")
    base = "https://api.hcnsec.cn/v1"
    model = "step-5-preview"
    opener = urllib.request.build_opener()
    for endpoint, payload in (
        ("responses", {"model": model, "input": "Reply with OK only.", "stream": False, "max_output_tokens": 64}),
        ("chat/completions", {"model": model, "messages": [{"role": "user", "content": "Reply with OK only."}],
                              "stream": False, "max_tokens": 64}),
    ):
        request = urllib.request.Request(
            f"{base}/{endpoint}", data=json.dumps(payload).encode(),
            headers={"Authorization": f"Bearer {token}", "Content-Type": "application/json"}, method="POST")
        try:
            with opener.open(request, timeout=90) as response:
                status, body = response.status, response.read(8192).decode(errors="replace")
        except urllib.error.HTTPError as exc:
            status, body = exc.code, exc.read(8192).decode(errors="replace")
        except Exception as exc:
            status, body = None, str(exc)
        print(json.dumps({"endpoint": f"{base}/{endpoint}", "model": model, "http_status": status,
                          "response_preview": body.replace(token, "[REDACTED]")[:2000]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
