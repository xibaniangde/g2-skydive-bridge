"""Local operator and SSH stdio transport for the G2 desktop panel."""

import sys, os, json, pathlib, urllib.request, webbrowser, signal
from restart_scene import locked, request_retry, can_retry, ERROR
from urllib.error import HTTPError

base = pathlib.Path(__file__).resolve().parent
url = "http://127.0.0.1:18761/"


def key():
    return (base / ".access").read_text().strip()


opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def call(o):
    try:
        method = o.get("op")
        if method == "state":
            path = "state?since=" + str(int(o.get("since", -1)))
            body = None
        elif method == "cmd":
            path = "cmd"
            body = json.dumps(dict(seq=o["seq"], cmd=o["cmd"])).encode()
        else:
            raise ValueError("unsupported")
        req = urllib.request.Request(
            url + path, data=body, headers={"X-G2-Key": key(), "Content-Type": "application/json"}
        )
        try:
            with opener.open(req, timeout=12) as response:
                return response.read().decode()
        except HTTPError as e:
            if e.code == 400:
                return e.read().decode()
            raise
    except Exception as e:
        return json.dumps({"ok": False, "error": str(e), "phase": "offline"})


def operator(o):
    op = o.get("op")
    lock = locked(exclusive=op == "reset")
    if lock is None:
        if op == "state":
            return json.dumps(dict(ok=True, phase="resetting", note="正在重新加载当前场景"))
        return json.dumps(dict(ok=False, error="重置中，请等待新场景就绪"))
    with lock:
        if op == "reset":
            return json.dumps(
                request_retry(o, json.loads(call({"op": "state", "since": -1})), lock)
            )
        if op == "state":
            # Transmit capabilities even for clients which missed the original handshake.
            r = json.loads(call(o))
            r["can_retry"] = can_retry(r)
            if r.get("phase") == "offline" and ERROR.is_file():
                r.update(phase="error", note=ERROR.read_text()[:150], ok=True)
            return json.dumps(r, ensure_ascii=False, separators=(",", ":"))
        return call(o)


cmd = sys.argv[1]
if cmd == "link":
    print('{"type":"hello"}')
    for line in sys.stdin:
        try:
            if len(line) > 2048:
                raise ValueError("Request too large")
            print(operator(json.loads(line)))
        except Exception as e:
            print(json.dumps({"ok": False, "error": str(e)}))
elif cmd == "status":
    data = json.loads(call(dict(op="state", since=-1)))
    if data.get("phase") == "offline" and (base / "latest" / "status.json").is_file():
        data = json.loads((base / "latest" / "status.json").read_text())
        data["server_online"] = False
    data.pop("images", None)
    print(json.dumps(data, ensure_ascii=False, indent=2))
elif cmd == "view":
    if json.loads(call({"op": "state"})).get("phase") == "offline":
        sys.exit("No active server. Start ./g2sky run --view first.")
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        sys.exit("Run ./g2sky view on the simulation host desktop.")
    os.execv(sys.executable, [sys.executable, "-B", "-u", str(base / "watch.py"), "--session"])
elif cmd == "stop":
    info = json.loads(call({"op": "state"}))
    if "pid" not in info:
        sys.exit("No active service.")
    pid = int(info["pid"])
    if (
        pid <= 1
        or not (base / "bridge.py").samefile(pathlib.Path("/proc", str(pid), "cwd", "bridge.py"))
        or b"bridge.py\x00run\x00" not in pathlib.Path("/proc", str(pid), "cmdline").read_bytes()
    ):
        sys.exit("Unexpected process. No changes.")
    os.kill(pid, signal.SIGTERM)
    print("Stop requested for this simulation only.", pid)
