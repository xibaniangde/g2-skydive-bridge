"""Loopback viewer for the GenieSim G2 simulation. Python standard library only.

Run "python watch.py" to open the browser or "python watch.py --no-open"
to print a private local URL for manual use. Keep the terminal open. Ctrl+C
ends this viewer and its SSH child. The simulator has a separate lifecycle.

"python watch.py --status" requests one snapshot from the host without starting
HTTP or opening a browser. It omits camera frames and never sends a command.

index.html reads the fragment of http://127.0.0.1:18763/#<token> and sends
X-G2-Key on GET /state?since=0 and POST /cmd {"seq":1,"cmd":"move 5 0 0"}.
An interrupted POST may have executed. Always inspect the next state before
issuing another command. The proxy never retries a POST.
"""

import argparse
import hashlib
import shlex
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import re
import secrets
import subprocess
import sys
import threading
import webbrowser
import os
import time
import urllib.request


ADDRESS = ("127.0.0.1", 18763)
HOST = f"{ADDRESS[0]}:{ADDRESS[1]}"
ORIGIN = f"http://{HOST}"
PAGE = Path(__file__).resolve().with_name("index.html")


def transport(args):
    if not args.ssh:
        if not sys.platform.startswith("linux"):
            raise ValueError("Remote viewers need --ssh USER@HOST")
        return [sys.executable, "-B", "-u", str(PAGE.with_name("access.py")), "link"]
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.@-]*", args.ssh):
        raise ValueError("Use a plain SSH alias or user@hostname")
    if not 1 <= args.port <= 65535:
        raise ValueError("Invalid SSH port")
    directory = args.remote_dir
    if not directory or any(c in directory for c in ("\n", "\r", "\0")):
        raise ValueError("Set --remote-dir to a Linux path")
    if directory.startswith("~/"):
        quoted = '"$HOME"/' + shlex.quote(directory[2:])
    else:
        quoted = shlex.quote(directory)
    cmd = [
        "ssh",
        "-T",
        "-o",
        "BatchMode=yes",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "ClearAllForwardings=yes",
        "-o",
        "ForwardAgent=no",
        "-o",
        "ForwardX11=no",
        "-o",
        "ConnectTimeout=8",
        "-o",
        "ServerAliveInterval=10",
        "-o",
        "ServerAliveCountMax=2",
    ]
    if args.identity:
        cmd.extend(["-i", str(Path(args.identity).expanduser()), "-o", "IdentitiesOnly=yes"])
    if args.port != 22:
        cmd.extend(["-p", str(args.port)])
    return cmd + [args.ssh, "cd -- " + quoted + " && ./g2sky link"]


MAX_REPLY = 32 * 1024 * 1024
MAX_SAFE_INTEGER = (1 << 53) - 1
STATUS_FIELDS = (
    "phase",
    "seq",
    "instance",
    "seed",
    "arm",
    "commands",
    "steps",
    "actual_steps",
    "relaxed",
    "stage_limits",
    "can_retry",
    "note",
    "run",
    "results",
    "error",
)


class LinkError(Exception):
    pass


def read_lines(stream, mailbox):
    """Binary pipe reader. Windows select() cannot wait on subprocess pipes."""
    try:
        while True:
            line = stream.readline(MAX_REPLY + 1)
            if len(line) > MAX_REPLY or not line.endswith(b"\n"):
                mailbox.put_nowait(None)
                return
            mailbox.put_nowait(line)
    except (OSError, ValueError, queue.Full):
        # A caller may be tearing down this session after a timeout.
        try:
            mailbox.put_nowait(None)
        except queue.Full:
            pass


class Link:
    """One request in flight. Each new SSH process gets its own reply queue."""

    def __init__(self, command):
        self.command = command
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.process = None
        self.reader = None

    def _drop(self):
        proc, self.process = self.process, None
        if proc is None:
            return
        try:
            if proc.poll() is None:
                proc.kill()
            proc.wait(timeout=3)
        except (OSError, subprocess.TimeoutExpired):
            pass
        if self.reader is not None:
            self.reader.join(timeout=1)
            self.reader = None
        for stream in (proc.stdin, proc.stdout):
            try:
                stream.close()
            except OSError:
                pass

    def close(self):
        self.closed.set()
        # Unblock a pending read promptly on Ctrl+C.
        proc = self.process
        if proc is not None and proc.poll() is None:
            try:
                proc.kill()
            except OSError:
                pass
        with self.lock:
            self._drop()

    def _receive(self, timeout):
        raw = self.mailbox.get(timeout=timeout)
        if raw is None:
            raise LinkError("simulation host link ended or sent an incomplete response")
        msg = json.loads(raw)
        if not isinstance(msg, dict):
            raise LinkError("Invalid response from simulation host")
        return msg

    def _connect(self):
        self._drop()
        self.mailbox = queue.Queue(maxsize=3)
        # The command line is fixed. Browser input travels only as JSON on stdin.
        self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.reader = threading.Thread(
            target=read_lines, args=(self.process.stdout, self.mailbox), daemon=True
        )
        self.reader.start()
        if self._receive(15).get("type") != "hello":
            raise LinkError("Unexpected simulation host handshake")

    def request(self, obj):
        is_read = obj["op"] == "state"
        line = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode() + b"\n"
        with self.lock:
            for attempt in range(2 if is_read else 1):
                if self.closed.is_set():
                    raise LinkError("Viewer stopped")
                try:
                    if self.process is None or self.process.poll() is not None:
                        self._connect()
                    self.process.stdin.write(line)
                    self.process.stdin.flush()
                    return self._receive(20 if is_read else 60)
                except (LinkError, OSError, ValueError, queue.Empty) as exc:
                    self._drop()
                    if is_read and attempt == 0:
                        continue
                    if not is_read:
                        raise LinkError(
                            "Command outcome unknown. Refresh state before any new command."
                        ) from exc
                    raise LinkError(
                        "simulation host link unavailable. Check SSH and g2sky link."
                    ) from exc


class Viewer(BaseHTTPRequestHandler):
    timeout = 8

    def log_message(self, *args):
        pass  # Avoid logging URL parameters and repeated camera polls.

    def _send(self, code, data, mime="application/json; charset=utf-8"):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False, separators=(",", ":")).encode()
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'none'; script-src 'unsafe-inline'; "
            "style-src 'unsafe-inline'; img-src 'self' data: blob:; connect-src 'self'; "
            "base-uri 'none'; frame-ancestors 'none'; form-action 'none'",
        )
        self.end_headers()
        self.wfile.write(data)

    def _error(self, code, reason):
        self._send(code, {"ok": False, "error": reason})

    def _allowed(self, require_key):
        if self.headers.get_all("Host") != [HOST]:
            return False
        if self.headers.get_all("Origin", []) not in ([], [ORIGIN]):
            return False
        if self.headers.get("Sec-Fetch-Site", "none") not in ("none", "same-origin"):
            return False
        if require_key:
            values = self.headers.get_all("X-G2-Key", [])
            return (
                len(values) == 1
                and values[0].isascii()
                and hmac.compare_digest(values[0], self.server.key)
            )
        return True

    def _rpc(self, obj):
        try:
            self._send(200, self.server.link.request(obj))
        except LinkError as exc:
            self._error(503, str(exc))
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass  # The browser may have closed while waiting for a response.

    def do_GET(self):
        page = self.path in ("/", "/index.html")
        if not self._allowed(require_key=not page):
            return self._error(403, "Forbidden")
        if page:
            try:
                html = PAGE.read_bytes()
            except OSError:
                return self._error(500, "index.html unavailable")
            return self._send(200, html, "text/html; charset=utf-8")
        match = re.fullmatch(r"/state(?:\?since=(-1|[0-9]{1,16}))?", self.path)
        if not match or int(match[1] or 0) > MAX_SAFE_INTEGER:
            return self._error(400, "Expected /state?since=N")
        self._rpc({"op": "state", "since": int(match[1] or 0)})

    def do_POST(self):
        if not self._allowed(require_key=True):
            return self._error(403, "Forbidden")
        if self.path not in ("/cmd", "/reset"):
            return self._error(404, "Unknown path")
        sizes = self.headers.get_all("Content-Length", [])
        if (
            "Transfer-Encoding" in self.headers
            or len(sizes) != 1
            or not re.fullmatch("[0-9]{1,4}", sizes[0])
            or not 1 <= int(sizes[0]) <= 4096
        ):
            return self._error(400, "Expected a short JSON body")
        if self.headers.get_content_type() != "application/json":
            return self._error(415, "Expected application/json")
        try:
            payload = self.rfile.read(int(sizes[0]))
            obj = json.loads(payload.decode("utf-8"))
            if self.path == "/reset":
                if (
                    len(payload) != int(sizes[0])
                    or not isinstance(obj, dict)
                    or set(obj) != {"run", "seq", "instance"}
                    or type(obj["seq"]) is not int
                    or not 0 <= obj["seq"] <= MAX_SAFE_INTEGER
                    or type(obj["instance"]) is not int
                    or obj["instance"] not in range(20)
                    or not isinstance(obj["run"], str)
                    or not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[0-9]{6}_desktop", obj["run"])
                ):
                    return self._error(400, "Invalid scene reference")
                return self._rpc({"op": "reset", **obj})
            if (
                len(payload) != int(sizes[0])
                or not isinstance(obj, dict)
                or set(obj) != {"seq", "cmd"}
                or type(obj["seq"]) is not int
                or not 0 <= obj["seq"] <= MAX_SAFE_INTEGER
                or not isinstance(obj["cmd"], str)
                or len(obj["cmd"]) > 256
                or not obj["cmd"].isprintable()
                or not obj["cmd"].strip()
            ):
                raise ValueError
        except (ValueError, RecursionError, TimeoutError):
            return self._error(400, "Expected seq integer and cmd on one line")
        self._rpc({"op": "cmd", "seq": obj["seq"], "cmd": obj["cmd"]})


def main():
    if os.name == "posix":
        os.umask(0o077)
    parser = argparse.ArgumentParser(description="View the GenieSim G2 simulation over SSH")
    parser.add_argument(
        "--no-open", action="store_true", help="Print the URL without opening a browser"
    )
    parser.add_argument(
        "--session", action="store_true", help="Exit with the current simulation host session"
    )
    parser.add_argument(
        "--status", action="store_true", help="Read status once without starting HTTP"
    )
    parser.add_argument("--ssh", metavar="USER@HOST", help="Read from a remote simulation host")
    parser.add_argument(
        "--remote-dir", default="~/g2-skydive-bridge", help="Bridge directory on that host"
    )
    parser.add_argument(
        "--port", type=int, default=22, help="SSH port, defaults to the OpenSSH configuration"
    )
    parser.add_argument("--identity", help="Optional path to a local SSH identity")
    args = parser.parse_args()
    try:
        cmd = transport(args)
    except ValueError as error:
        parser.error(str(error))
    tag = hashlib.sha256(json.dumps(cmd).encode()).hexdigest()[:12]
    SESSION = Path(os.environ.get("LOCALAPPDATA", Path.home())) / (
        ".G2SkyPanel-" + tag + ".session"
    )
    link = Link(cmd)
    try:
        if args.status:
            info = link.request({"op": "state", "since": 0})
            fields = {k: info[k] for k in STATUS_FIELDS if k in info}
            if not fields:
                raise LinkError("No status fields in simulation host response")
            print(json.dumps(fields, ensure_ascii=False, indent=2))
            return 0
        if not PAGE.is_file():
            raise LinkError(f"Missing {PAGE}")
        if SESSION.is_file():
            old = SESSION.read_text().strip()
            if re.fullmatch(r"[0-9a-f]{64}", old):
                try:
                    req = urllib.request.Request(
                        ORIGIN + "/state?since=0", headers={"X-G2-Key": old}
                    )
                    with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(
                        req, timeout=5
                    ) as res:
                        running = json.load(res).get("phase") == "ready" or res.status == 200
                    if running:
                        if args.no_open:
                            print(ORIGIN + "/#" + old, flush=True)
                        else:
                            webbrowser.open(ORIGIN + "/#" + old, new=2)
                        return 0
                except (OSError, ValueError):
                    pass
            if SESSION.is_symlink():
                raise LinkError("Unexpected viewer session link")
            SESSION.unlink(missing_ok=True)
        with ThreadingHTTPServer(ADDRESS, Viewer) as server:
            server.link = link
            server.key = secrets.token_hex(32)
            url = ORIGIN + "/#" + server.key
            with SESSION.open("x", encoding="ascii") as session:
                session.write(server.key)
            if not args.session:
                print("Private viewer URL (keep this terminal open, Ctrl+C to exit):", flush=True)
                print(url, flush=True)
            if not args.no_open:
                webbrowser.open(url, new=2)

            def expire():
                misses = 0
                while not link.closed.wait(10):
                    try:
                        info = link.request({"op": "state", "since": -1})
                        if info.get("phase") in ("done", "stopped", "error"):
                            link.closed.wait(30)
                            break
                        misses = misses + 1 if info.get("phase") == "offline" else 0
                    except LinkError:
                        misses += 1
                    if misses >= 4:
                        break
                if not link.closed.is_set():
                    server.shutdown()

            if args.session:
                threading.Thread(target=expire, daemon=True).start()
            try:
                server.serve_forever(poll_interval=0.2)
            finally:
                if SESSION.exists() and SESSION.read_text().strip() == server.key:
                    SESSION.unlink()
    except KeyboardInterrupt:
        pass
    except (OSError, LinkError) as exc:
        print(f"Viewer error: {exc}", file=sys.stderr)
        return 1
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
