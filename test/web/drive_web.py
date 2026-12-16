"""Task 26 phone remote for the drive motors and music alarm."""

import argparse
import asyncio
import collections
import json
import os
import re
import shutil
import signal
import tempfile
import threading
from contextlib import AsyncExitStack
from datetime import datetime
from functools import partial
from http import HTTPStatus
from pathlib import Path

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response


PAGE = Path(__file__).with_name("index.html").read_bytes()
HOME = Path(__file__).with_name("home.html").read_bytes()
RACE = Path(__file__).with_name("race.html").read_bytes()
CONTROL = Path(__file__).with_name("control.html").read_bytes()
GALLERY = Path(__file__).with_name("gallery.html").read_bytes()
TELEMETRY = {"on": False, "d": -1, "ir": 0, "s": 0, "m": 0, "a": 0, "v": 50, "safe": 1,
             "ph": 0, "wifi": 0, "pwr": 0, "follow": 0}

FOLLOW = {"proc": None, "task": None, "active": False}


async def refresh_host_status():
    """Wi-Fi 信号与电源状态（/proc/net/wireless、vcgencmd throttled）。"""
    try:
        text = Path("/proc/net/wireless").read_text("ascii", errors="ignore")
        for line in text.splitlines():
            if "wlan0" in line:
                fields = line.split()
                TELEMETRY["wifi"] = int(float(fields[3]))
                break
    except (OSError, ValueError, IndexError):
        pass
    try:
        proc = await asyncio.create_subprocess_exec(
            "/usr/bin/vcgencmd", "get_throttled",
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
        out, _ = await asyncio.wait_for(proc.communicate(), 2)
        text = out.decode("ascii", "ignore").strip()
        if "=" in text:
            TELEMETRY["pwr"] = 1 if int(text.split("=", 1)[1], 16) & 0x1 else 0
    except (OSError, ValueError, TimeoutError):
        pass


async def _host_status_loop():
    while True:
        await refresh_host_status()
        await asyncio.sleep(2)


async def follow_stop(writer=None):
    proc, task = FOLLOW["proc"], FOLLOW["task"]
    FOLLOW["proc"] = None
    FOLLOW["task"] = None
    FOLLOW["active"] = False
    TELEMETRY["follow"] = 0
    if proc is not None and proc.returncode is None:
        try:
            proc.kill()
        except ProcessLookupError:
            pass
    if task is not None and not task.done():
        task.cancel()
    if writer is not None:
        try:
            writer.write(b"ONE")
            await asyncio.wait_for(writer.drain(), 0.5)
        except (OSError, TimeoutError):
            pass


async def follow_start(ws, writer, color="red"):
    color = color if color in ("red", "green", "blue", "yellow") else "red"
    if FOLLOW["active"]:
        await ws.send("follow on")
        return
    helper = Path(__file__).with_name("follow.py")
    if not helper.exists():
        await ws.send("follow error missing helper")
        return
    args = ["/usr/bin/python3", str(helper), "--color", color]
    try:
        proc = await asyncio.create_subprocess_exec(
            *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
    except OSError:
        await ws.send("follow error spawn failed")
        return
    FOLLOW["proc"] = proc
    FOLLOW["active"] = True
    TELEMETRY["follow"] = 1
    try:
        writer.write(b"ONV040")
        await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
    except (OSError, TimeoutError):
        pass
    async def pump():
        try:
            while True:
                line = await proc.stdout.readline()
                if not line:
                    break
                cmd = line.decode("ascii", "ignore").strip().upper()
                if cmd in COMMANDS:
                    try:
                        writer.write(cmd.encode("ascii"))
                        await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
                    except (OSError, TimeoutError):
                        break
        finally:
            try:
                writer.write(b"ONE")
                await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
            except (OSError, TimeoutError):
                pass
    FOLLOW["task"] = asyncio.create_task(pump())
    await ws.send("follow on")
COMMANDS = {"ONA", "ONB", "ONC", "OND", "ONE", "ONM", "ONN", "ONO", "ONP",
            "ONQ", "ONS", "ONT"}
MOTION_TIMEOUT = 0.45
SESSION_TIMEOUT = 1.5
CODE = Path(__file__).resolve().parent.parent
PLAYER = CODE / "sound" / "alarm_music"
# xj1.c prints without fflush; a pipe would hide its startup lines until exit.
STDBUF = shutil.which("stdbuf")

# Course programs run as children while task26_motor parks its own GPIO writes.
# ONZ parks the daemon, ONY hands the pins back (see task26_motor.c).
HOLD_COMMAND = b"ONZ"
RESUME_COMMAND = b"ONY"
MODE_GRACE = 0.15
MODE_STOP_GRACE = 3.0
MODE_MAX_SECONDS = 600.0
MODES = {
    "xj1": ("循迹", str(CODE / "trace" / "xj1")),
    "bz": ("红外避障", str(CODE / "avoid" / "bz")),
    "csbbz": ("超声波避障", str(CODE / "avoid" / "csbbz")),
}

# 与 code/ 一致：三个自动模式都是独立子进程（xj1 / bz / csbbz），
# 运行期间 ONZ 让守护进程停手、退出后 ONY 交还，模块之间互不干扰。
DAEMON_MODES = set()
XUNJI_COMMAND = b"ONX"

# Speed configuration: one global value drives the manual remote and scales a
# mode that follows it; each mode also keeps its own editable scheme. 50 is the
# neutral point (global 50 == every mode's compiled defaults).
SPEED_MIN, SPEED_MAX = 20, 100
SPEEDS_FILE = Path(__file__).with_name("speeds.json")
RECORD_LIMIT = 20
SPEED_DEFAULTS = {
    "xj1": {"go": 35, "turn": 50, "back": 35},
    "bz": {"go": 40, "fast": 55, "slow": 22, "turn": 42, "back": 35},
    "csbbz": {"go": 60, "back": 50, "turn": 50},
}
MODE_LABELS = {"xj1": "循迹", "bz": "红外", "csbbz": "超声"}


def speed_value(raw, fallback):
    try:
        value = int(raw)
    except (TypeError, ValueError):
        return fallback
    return max(0, min(100, value))


class Speeds:
    """Global manual speed plus per-mode schemes, persisted to speeds.json."""

    def __init__(self):
        self.data = self._load()

    # ---- loading and validation ----
    def _load(self):
        try:
            raw = json.loads(SPEEDS_FILE.read_text("utf-8"))
        except (OSError, ValueError):
            raw = {}
        return self._normalize(raw)

    @staticmethod
    def _clean_modes(raw_modes):
        modes = {}
        source = raw_modes if isinstance(raw_modes, dict) else {}
        for name, defaults in SPEED_DEFAULTS.items():
            entry = source.get(name) if isinstance(source.get(name), dict) else {}
            params = entry.get("params") if isinstance(entry.get("params"), dict) else {}
            modes[name] = {
                "follow": bool(entry.get("follow", False)),
                "params": {key: speed_value(params.get(key), value)
                           for key, value in defaults.items()},
            }
        return modes

    def _normalize(self, raw):
        if not isinstance(raw, dict):
            raw = {}
        data = {"global": max(SPEED_MIN, min(SPEED_MAX, speed_value(raw.get("global"), 50))),
                "modes": self._clean_modes(raw.get("modes")),
                "records": []}
        records = raw.get("records")
        if isinstance(records, list):
            for record in records[:RECORD_LIMIT]:
                clean = self._clean_record(record)
                if clean:
                    data["records"].append(clean)
        return data

    def _clean_record(self, raw):
        if not isinstance(raw, dict) or not isinstance(raw.get("id"), str) or not raw["id"]:
            return None
        return {
            "id": raw["id"][:32],
            "at": str(raw.get("at", ""))[:19],
            "global": max(SPEED_MIN, min(SPEED_MAX, speed_value(raw.get("global"), 50))),
            "modes": self._clean_modes(raw.get("modes")),
        }

    def save(self):
        try:
            temporary = SPEEDS_FILE.with_suffix(".tmp")
            temporary.write_text(json.dumps(self.data, ensure_ascii=False, indent=2), "utf-8")
            os.replace(temporary, SPEEDS_FILE)
        except OSError as error:
            print(f"speed: save failed: {error}", flush=True)
            raise OSError("配置保存失败，请检查权限")

    # ---- queries ----
    def effective(self, name):
        mode = self.data["modes"][name]
        if not mode["follow"]:
            return dict(mode["params"])
        ratio = self.data["global"] / 50
        return {key: max(0, min(100, int(value * ratio + 0.5)))
                for key, value in SPEED_DEFAULTS[name].items()}

    def summary(self, record):
        parts = [f"全局 {record['global']}"]
        for name, label in MODE_LABELS.items():
            mode = record["modes"][name]
            if mode["follow"]:
                parts.append(f"{label} 全局")
            else:
                parts.append(f"{label} " + "/".join(str(v) for v in mode["params"].values()))
        return " · ".join(parts)

    def state(self):
        modes = {}
        for name in SPEED_DEFAULTS:
            modes[name] = dict(self.data["modes"][name], effective=self.effective(name))
        records = [dict(record, summary=self.summary(record))
                   for record in self.data["records"]]
        return {"global": self.data["global"], "modes": modes, "records": records}

    # ---- mutations ----
    def update(self, raw):
        if not isinstance(raw, dict):
            raise OSError("配置格式不对")
        if "global" in raw:
            value = raw["global"]
            if not isinstance(value, int):
                raise OSError("全局速度必须是整数")
            self.data["global"] = max(SPEED_MIN, min(SPEED_MAX, value))
        modes = raw.get("modes")
        if isinstance(modes, dict):
            for name, entry in modes.items():
                if name not in SPEED_DEFAULTS or not isinstance(entry, dict):
                    continue
                current = self.data["modes"][name]
                if "follow" in entry:
                    current["follow"] = bool(entry["follow"])
                params = entry.get("params")
                if isinstance(params, dict):
                    for key, value in params.items():
                        if key in SPEED_DEFAULTS[name] and isinstance(value, int):
                            current["params"][key] = max(0, min(100, value))
        self.save()

    def record(self):
        now = datetime.now()
        entry = {
            "id": now.strftime("%Y%m%d-%H%M%S"),
            "at": now.strftime("%Y-%m-%d %H:%M:%S"),
            "global": self.data["global"],
            "modes": json.loads(json.dumps(self.data["modes"])),
        }
        self.data["records"].insert(0, entry)
        del self.data["records"][RECORD_LIMIT:]
        self.save()
        return entry

    def restore(self, record_id):
        for record in self.data["records"]:
            if record["id"] == record_id:
                self.data["global"] = record["global"]
                self.data["modes"] = json.loads(json.dumps(record["modes"]))
                self.save()
                return
        raise OSError("找不到这条记录")

# The MJPEG streamer is started as a child so the page can switch it on and
# off; start.sh still supports --with-camera for a boot-time stream.
STREAMER_DIR = "/home/pi/mjpg-streamer/mjpg-streamer-experimental"
CAMERA_DEVICE = "/dev/v4l/by-id/usb-Generic_USB2.0_PC_CAMERA-video-index0"
CAMERA_PORT = 8080
CAMERA_INPUT = f"./input_uvc.so -d {CAMERA_DEVICE} -r 320x240 -f 10 -y -q 55 -n"
CAMERA_OUTPUT = f"./output_http.so -p {CAMERA_PORT} -w ./www -n"
CAMERA_GRACE = 0.9
# Snapshot capture. The streamer serves single frames on /?action=snapshot, but
# its very first frame after startup is a blank ~5 KB JPEG, so a frame is only
# accepted when it is a complete JPEG above MIN_BYTES; the rest are retried.
# Captured photos live in <repo>/resources, next to the other sample images.
# Only names this service produces are listed, so unrelated images stay hidden.
CAPTURES = CODE.parent / "resources"
CAPTURE_NAME = re.compile(r"\d{8}-\d{6}-\d{2}\.jpg")
CAPTURE_MIN_BYTES = 4_000   # 320x240 推流下的有效帧阈值（原 640x480 为 12000）
CAPTURE_RETRIES = 5
CAPTURE_RETRY_DELAY = 0.3
CAPTURE_WARMUP = 2.5
CAPTURE_TIMEOUT = 15
# Uploading runs git add/commit/push from the service account; the key in
# /root/.ssh is used by the root-owned service, so HOME must stay /root.
PUBLISH_TIMEOUT = 60
CAPTURE_KEEP = 30
# fswebcam grabs the first buffer, which is uninitialised white on this camera:
# -S 15 skips fifteen frames and -D 2 waits two seconds before the real frame.
FSWEBCAM = shutil.which("fswebcam") or "/usr/bin/fswebcam"
FSWEBCAM_ARGS = ("-r", "640x480", "-S", "15", "-D", "2", "--no-banner")


def jpeg_frame(data):
    """Return data when it is a complete, non-blank JPEG, else None."""
    if len(data) < CAPTURE_MIN_BYTES:
        return None
    if not data.startswith(b"\xff\xd8\xff") or not data.rstrip().endswith(b"\xff\xd9"):
        return None
    return data


def capture_files(limit=CAPTURE_KEEP):
    try:
        names = sorted((path.name for path in CAPTURES.glob("*.jpg")
                        if CAPTURE_NAME.fullmatch(path.name)), reverse=True)
    except OSError:
        return []
    return names[:limit]


def save_capture(data):
    CAPTURES.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    for index in range(1, 100):
        name = f"{stamp}-{index:02d}.jpg"
        try:
            with open(CAPTURES / name, "xb") as handle:
                handle.write(data)
        except FileExistsError:
            continue
        return name
    raise OSError("文件名冲突，请稍后再试")


async def snapshot_frame():
    reader, writer = await asyncio.wait_for(
        asyncio.open_connection("127.0.0.1", CAMERA_PORT), 1)
    try:
        writer.write(b"GET /?action=snapshot HTTP/1.0\r\nHost: 127.0.0.1\r\n\r\n")
        await writer.drain()
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 3)
        except (TimeoutError, asyncio.IncompleteReadError,
                asyncio.LimitOverrunError):
            return None
        length = None
        for line in head.decode("latin-1").split("\r\n")[1:]:
            if line.lower().startswith("content-length:"):
                try:
                    length = int(line.split(":", 1)[1].strip())
                except ValueError:
                    length = None
        if b" 200 " not in head.split(b"\r\n", 1)[0]:
            return None
        try:
            if length is not None:
                body = await asyncio.wait_for(reader.readexactly(length), 3)
            else:
                # output_http.so replies "Connection: close" without a length.
                chunks = []
                while True:
                    chunk = await asyncio.wait_for(reader.read(65536), 3)
                    if not chunk:
                        break
                    chunks.append(chunk)
                body = b"".join(chunks)
        except (TimeoutError, asyncio.IncompleteReadError):
            return None
    finally:
        writer.close()
        try:
            await writer.wait_closed()
        except OSError:
            pass
    return jpeg_frame(body)


async def fswebcam_frame():
    if not os.path.exists(CAMERA_DEVICE):
        raise OSError("摄像头设备不存在")
    if not os.access(FSWEBCAM, os.X_OK):
        raise OSError("未安装 fswebcam")
    with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as handle:
        path = Path(handle.name)
    try:
        process = await asyncio.create_subprocess_exec(
            FSWEBCAM, "-d", CAMERA_DEVICE, *FSWEBCAM_ARGS, str(path),
            stdout=asyncio.subprocess.DEVNULL,
            stderr=asyncio.subprocess.PIPE)
        try:
            _, error = await asyncio.wait_for(process.communicate(), CAPTURE_TIMEOUT)
        except TimeoutError:
            process.kill()
            await process.wait()
            raise
        if process.returncode != 0:
            lines = error.decode("utf-8", "replace").strip().splitlines()
            detail = lines[-1] if lines else ""
            if "busy" in detail.lower():
                raise OSError("摄像头被占用，请先停止视频服务")
            raise OSError(detail or "fswebcam 拍摄失败")
        data = path.read_bytes()
    finally:
        path.unlink(missing_ok=True)
    frame = jpeg_frame(data)
    if frame is None:
        raise OSError("fswebcam 返回空帧，请重试")
    return frame


async def capture_photo(camera):
    CAPTURES.mkdir(parents=True, exist_ok=True)
    if camera.running() or await camera.port_busy():
        # The sensor's auto-exposure needs ~2 s after the streamer opens it; the
        # frames before that are blank or washed out. Wait out the warm-up.
        if camera.running() and camera.started is not None:
            wait = CAPTURE_WARMUP - (asyncio.get_running_loop().time() - camera.started)
            if wait > 0:
                await asyncio.sleep(wait)
        frame = None
        for _ in range(CAPTURE_RETRIES):
            try:
                frame = await snapshot_frame()
            except (OSError, TimeoutError):
                frame = None
            if frame:
                break
            await asyncio.sleep(CAPTURE_RETRY_DELAY)
        if frame is None:
            raise OSError("抓帧失败，请检查 8080 视频服务")
    else:
        frame = await fswebcam_frame()
    return save_capture(frame)


async def capture_and_report(ws, camera):
    try:
        name = await capture_photo(camera)
    except (OSError, TimeoutError) as error:
        message = "capture error " + (str(error) or "拍照失败")
    else:
        message = "capture saved captures/" + name
    try:
        await ws.send(message)
    except (ConnectionClosed, OSError):
        pass


def last_line(text):
    lines = [line.strip() for line in text.strip().splitlines() if line.strip()]
    return lines[-1] if lines else ""


class Publisher:
    """Commit the photos under resources/ and push them to origin.

    git runs in its own task so the drive loop keeps answering heartbeats while
    the upload is in flight.
    """

    def __init__(self):
        self.task = None
        self.second = None

    def busy(self):
        return self.task is not None and not self.task.done()

    async def _git(self, *args):
        environment = dict(os.environ, HOME="/root", GIT_TERMINAL_PROMPT="0",
                           GIT_SSH_COMMAND="ssh -o BatchMode=yes")
        process = await asyncio.create_subprocess_exec(
            "git", "-C", str(CODE.parent), *args,
            stdin=asyncio.subprocess.DEVNULL,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
            env=environment)
        try:
            output, _ = await asyncio.wait_for(process.communicate(), PUBLISH_TIMEOUT)
        except TimeoutError:
            process.kill()
            await process.wait()
            raise
        return process.returncode, output.decode("utf-8", "replace").strip()

    async def publish(self, stamp):
        code, output = await self._git("status", "--porcelain", "--", "resources")
        if code != 0:
            raise OSError(last_line(output) or "git status 失败")
        updated = bool(output)
        if updated:
            code, output = await self._git("add", "-A", "--", "resources")
            if code != 0:
                raise OSError(last_line(output) or "git add 失败")
            code, output = await self._git(
                "commit", "-m", f"picture(s) uplode:{stamp}", "--", "resources")
            if code != 0:
                raise OSError(last_line(output) or "git commit 失败")
        code, output = await self._git("push")
        if code != 0:
            raise OSError(last_line(output) or "git push 失败")
        if not updated:
            return ""
        code, output = await self._git("rev-parse", "--short", "HEAD")
        return output if code == 0 else "?"


async def publish_and_report(ws, publisher, stamp):
    try:
        short = await publisher.publish(stamp)
    except (OSError, TimeoutError) as error:
        message = "publish error " + (str(error) or "上传失败")
    else:
        message = "publish done " + short if short else "publish up-to-date"
    try:
        await ws.send(message)
    except (ConnectionClosed, OSError):
        pass



def page_response(body):
    return Response(200, "OK", Headers({
        "Content-Type": "text/html; charset=utf-8",
        "Content-Length": str(len(body)),
        "Cache-Control": "no-store",
        "X-Frame-Options": "DENY",
    }), body)


async def serve_page(connection, request, *, combined_ports=()):
    combined = connection.local_address[1] in combined_ports
    path = request.path.split("?", 1)[0]
    if path == "/control":
        if request.headers.get("Origin") != "http://" + request.headers.get("Host", ""):
            return connection.respond(HTTPStatus.FORBIDDEN, "Origin mismatch\n")
        return None
    if combined and path == "/state":
        import gimbal
        try:
            pan, tilt = await asyncio.to_thread(gimbal.execute, "status")
            return Response(200, "OK", Headers({"Content-Type": "application/json",
                            "Cache-Control": "no-store"}), json.dumps({"pan": pan, "tilt": tilt}).encode())
        except (OSError, gimbal.NeedsCenter):
            return connection.respond(HTTPStatus.SERVICE_UNAVAILABLE, "Position unavailable\n")
    if combined and path == "/tele":
        return Response(200, "OK", Headers({"Content-Type": "application/json",
                        "Cache-Control": "no-store"}),
                        json.dumps(TELEMETRY, separators=(",", ":")).encode())
    if path in ("/race", "/race/", "/manual", "/manual/", "/control", "/control/"):
        if not combined:
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
        return page_response(CONTROL)
    if path in ("/gallery", "/gallery/"):
        if not combined:
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
        return page_response(GALLERY)
    if path == "/captures/index.json":
        if not combined:
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
        return Response(200, "OK", Headers({"Content-Type": "application/json",
                        "Cache-Control": "no-store"}),
                        json.dumps({"files": capture_files()}).encode())
    if path.startswith("/captures/"):
        if not combined:
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
        name = path[len("/captures/"):]
        # Only a plain .jpg file name may be read; reject traversal and dotfiles.
        if Path(name).name != name or not name.endswith(".jpg"):
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
        try:
            data = (CAPTURES / name).read_bytes()
        except OSError:
            return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
        return Response(200, "OK", Headers({"Content-Type": "image/jpeg",
                        "Content-Length": str(len(data)),
                        "Cache-Control": "no-store"}), data)
    if path != "/":
        return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
    return page_response(HOME if combined else PAGE)


class Alarm:
    """One player per controlling connection. GPIO playback runs outside the drive loop."""

    def __init__(self):
        self.enabled = False
        self.changed = asyncio.Event()
        self.closed = False
        self.beep_pending = False
        self.beep_player = None

    def request(self, enabled):
        self.enabled = enabled
        self.changed.set()

    def request_beep(self):
        if not self.beep_pending:
            self.beep_pending = True
            self.changed.set()

    def silence(self):
        self.request(False)
        self.beep_pending = False
        if self.beep_player is not None and self.beep_player.returncode is None:
            try:
                self.beep_player.terminate()
            except ProcessLookupError:
                pass

    async def play_beep(self, music):
        # An active music player inserts the two tones between score slices.
        # Otherwise a one-shot process releases GPIO immediately after the pair.
        player = music
        try:
            if player is None:
                player = await asyncio.create_subprocess_exec(
                    str(PLAYER), "--beep", stdout=asyncio.subprocess.PIPE)
            self.beep_player = player
            if not self.beep_pending or self.closed:
                return
            if music is None:
                if await asyncio.wait_for(player.stdout.readline(), 1) != b"ready\n":
                    raise OSError("buzzer initialization failed")
            else:
                player.send_signal(signal.SIGUSR1)
            if await asyncio.wait_for(player.stdout.readline(), 1.5) != b"beep done\n":
                raise OSError("double beep interrupted")
        finally:
            self.beep_player = None
            if player is not None and music is None:
                await self.stop_player(player)

    async def run(self, ws):
        player = None
        try:
            while not self.closed:
                if player is None:
                    await self.changed.wait()
                else:
                    try:
                        await asyncio.wait_for(self.changed.wait(), 0.15)
                    except TimeoutError:
                        if player.returncode is None:
                            continue
                        self.enabled = False
                        player = None
                        await ws.send("alarm error")
                        continue
                self.changed.clear()
                if self.closed:
                    break
                if self.enabled and player is None:
                    try:
                        player = await asyncio.create_subprocess_exec(
                            str(PLAYER),
                            stdout=asyncio.subprocess.PIPE)
                        ready = await asyncio.wait_for(player.stdout.readline(), 1)
                        if ready != b"ready\n":
                            raise OSError("buzzer initialization failed")
                    except (OSError, TimeoutError):
                        self.enabled = False
                        if player is not None:
                            await self.stop_player(player)
                            player = None
                        await ws.send("alarm error")
                        if self.beep_pending:
                            self.beep_pending = False
                            await ws.send("beep error")
                        continue
                if not self.enabled and player is not None:
                    await self.stop_player(player)
                    player = None
                if not self.closed:
                    await ws.send("alarm on" if player else "alarm off")
                if self.beep_pending and not self.closed:
                    try:
                        await self.play_beep(player)
                        result = "beep done"
                    except (OSError, TimeoutError):
                        result = "beep error" if self.beep_pending else "beep cancelled"
                    self.beep_pending = False
                    if not self.closed:
                        await ws.send(result)
        finally:
            if player is not None:
                await self.stop_player(player)

    @staticmethod
    async def stop_player(player):
        if player.returncode is None:
            try:
                player.terminate()
                await asyncio.wait_for(player.wait(), 1)
            except TimeoutError:
                player.kill()
            except ProcessLookupError:
                pass
        await player.wait()


class GimbalSession:
    def __init__(self, ws):
        self.ws = ws
        self.task = None
        self.taunt_stop = None

    def stop_taunt(self):
        if self.taunt_stop is not None:
            self.taunt_stop.set()

    async def apply(self, action, *, stop=None, after=None):
        import gimbal
        if after is not None:
            # An I²C write already in progress must finish before centering.
            await after
        try:
            if action == "taunt":
                position = await asyncio.to_thread(gimbal.taunt, stop)
            else:
                position = await asyncio.to_thread(gimbal.execute, action)
            reply = "paused" if position is None else f"{position[0]} {position[1]}"
        except gimbal.NeedsCenter:
            reply = "center-needed"
        except OSError:
            reply = "error"
        try:
            prefix = "taunt " if action == "taunt" else "gimbal "
            await self.ws.send(prefix + reply)
        except ConnectionClosed:
            pass

    async def request(self, action):
        if self.task and not self.task.done():
            if action == "center" and self.taunt_stop is not None:
                self.stop_taunt()
                self.taunt_stop = None
                self.task = asyncio.create_task(self.apply("center", after=self.task))
                return
            await self.ws.send("gimbal busy")
        else:
            self.taunt_stop = threading.Event() if action == "taunt" else None
            self.task = asyncio.create_task(self.apply(action, stop=self.taunt_stop))


class IrRemote:
    """Run the LIRC remote control as a child process.

    ir_car.c sends its motion commands to the motor daemon over TCP, so it
    runs while the page is idle and is stopped the moment the page takes the
    wheels over (the daemon accepts a single client).
    """

    def __init__(self, program, port=2001):
        self.program = program
        self.port = port
        self.process = None

    def running(self):
        return self.process is not None and self.process.returncode is None

    async def start(self):
        if self.program is None or self.running():
            return
        if not os.access(self.program, os.X_OK):
            print(f"ir: {self.program} is not executable", flush=True)
            return
        try:
            self.process = await asyncio.create_subprocess_exec(
                self.program, "--drive", "--port", str(self.port),
                cwd=os.path.dirname(self.program) or "/",
                stdin=asyncio.subprocess.DEVNULL,
                start_new_session=True)
        except OSError as error:
            print(f"ir: start failed: {error.strerror or error}", flush=True)
            self.process = None
            return
        await asyncio.sleep(0.4)
        if self.process is not None and self.process.returncode is not None:
            print("ir: exited right after start (check lircd and the remote name)",
                  flush=True)
            self.process = None

    async def stop(self):
        process = self.process
        self.process = None
        if process is None or process.returncode is not None:
            return
        try:
            process.send_signal(signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            await asyncio.wait_for(process.wait(), 2)
        except TimeoutError:
            process.kill()
            try:
                await asyncio.wait_for(process.wait(), 2)
            except TimeoutError:
                pass


class Camera:
    """Own the mjpg-streamer child so the manual page can switch it on and off."""

    def __init__(self):
        self.process = None
        self.task = None
        self.capture_task = None
        self.started = None
        self.log = collections.deque(maxlen=40)

    def running(self):
        return self.process is not None and self.process.returncode is None

    @staticmethod
    async def port_busy():
        try:
            _, writer = await asyncio.wait_for(
                asyncio.open_connection("127.0.0.1", CAMERA_PORT), 0.5)
        except (OSError, TimeoutError):
            return False
        writer.close()
        try:
            await writer.wait_closed()
        except OSError:
            pass
        return True

    async def status(self):
        if self.running():
            return "running"
        if await self.port_busy():
            return "external"
        return "stopped"

    async def start(self):
        if self.running():
            return "running", None
        if await self.port_busy():
            return "external", None
        if not os.path.exists(CAMERA_DEVICE):
            return "error", "摄像头设备不存在"
        binary = os.path.join(STREAMER_DIR, "mjpg_streamer")
        if not os.access(binary, os.X_OK):
            return "error", "mjpg_streamer 不可执行"
        self.log.clear()
        try:
            self.process = await asyncio.create_subprocess_exec(
                binary, "-i", CAMERA_INPUT, "-o", CAMERA_OUTPUT,
                cwd=STREAMER_DIR,
                stdin=asyncio.subprocess.DEVNULL,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                start_new_session=True)
        except OSError as error:
            self.process = None
            return "error", f"启动失败：{error.strerror or error}"
        self.started = asyncio.get_running_loop().time()
        self.task = asyncio.create_task(self._drain())
        await asyncio.sleep(CAMERA_GRACE)
        if self.process.returncode is not None:
            tail = "；".join(list(self.log)[-2:]) or "进程提前退出"
            self.process = None
            self.started = None
            return "error", f"启动失败：{tail}"
        return "running", None

    async def _drain(self):
        process = self.process
        if process is None or process.stdout is None:
            return
        try:
            async for line in process.stdout:
                text = line.decode("utf-8", "replace").strip()
                if text:
                    self.log.append(text)
        except (OSError, ValueError):
            pass
        finally:
            try:
                await process.wait()
            except OSError:
                pass

    async def stop(self):
        process = self.process
        self.process = None
        if process is not None and process.returncode is None:
            try:
                process.send_signal(signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                await asyncio.wait_for(process.wait(), 3)
            except TimeoutError:
                process.kill()
                try:
                    await asyncio.wait_for(process.wait(), 3)
                except TimeoutError:
                    pass
        if self.task is not None:
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
            self.task = None
        self.started = None
        return "stopped"


class ModeRunner:
    """Run one course program while the motor daemon parks its GPIO output.

    The programs under /home/pi/code drive the wheel pins themselves, so the
    daemon must stop writing them first (ONZ) and take them back afterwards
    (ONY). Their own SIGINT handler parks the wheels before they exit.
    """

    def __init__(self, ws, writer, speeds):
        self.ws = ws
        self.writer = writer
        self.speeds = speeds
        self.process = None
        self.task = None
        self.name = None
        self.held = False
        self.started = 0.0

    async def send(self, text):
        try:
            await self.ws.send(text)
        except (ConnectionClosed, OSError):
            pass

    async def hold(self):
        if self.held:
            return
        self.writer.write(HOLD_COMMAND)
        await self.writer.drain()
        self.held = True

    async def resume(self):
        if not self.held:
            return
        self.held = False
        self.writer.write(RESUME_COMMAND)
        await self.writer.drain()

    def busy(self):
        return self.process is not None or self.task is not None

    async def start(self, name):
        if name not in MODES:
            await self.send(f"mode error 未知模式 {name}")
            return
        if self.busy():
            await self.send("mode error 已有模式在运行")
            return
        if name in DAEMON_MODES:
            # 循迹跑在电机守护进程内部，它同时负责超声波/红外避障仲裁。
            self.name = name
            try:
                self.writer.write(XUNJI_COMMAND)
                await self.writer.drain()
            except OSError:
                self.name = None
                await self.send("mode error 电机后台不可用")
                return
            await self.send_xunji_speed()
            self.started = asyncio.get_running_loop().time()
            await self.send(f"mode state {name} running")
            self.task = asyncio.create_task(self.supervise_daemon())
            return
        self.name = name
        try:
            await self.hold()
        except OSError:
            self.name = None
            await self.send("mode error 电机后台不可用")
            return
        await self.send(f"mode state {name} starting")
        if name == "csbbz":
            # pca9685Setup() in csbbz reinitialises the chip shared with the gimbal.
            await self.send("mode log csbbz 超声波扫测会重置云台通道，结束后请回中")
        await asyncio.sleep(MODE_GRACE)
        command = [MODES[name][1]]
        if STDBUF is not None:
            command = [STDBUF, "-oL", "-eL"] + command
        try:
            self.process = await asyncio.create_subprocess_exec(
                *command, cwd=str(CODE),
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
                start_new_session=True)
        except OSError as error:
            self.process = None
            self.name = None
            try:
                await self.resume()
            except OSError:
                pass
            await self.send(f"mode error 启动失败: {error.strerror or error}")
            return
        self.started = asyncio.get_running_loop().time()
        await self.update_speed()
        self.task = asyncio.create_task(self.supervise())

    async def send_xunji_speed(self):
        """把循迹的 go/turn/back 速度发给守护进程（ONg### ONt### ONb###）。"""
        params = self.speeds.effective("xj1")
        frame = "".join(f"ON{key}{params[name]:03d}"
                        for key, name in (("g", "go"), ("t", "turn"), ("b", "back")))
        try:
            self.writer.write(frame.encode("ascii"))
            await self.writer.drain()
        except OSError:
            pass

    async def update_speed(self):
        """Push the effective speed scheme into the running mode's stdin."""
        if self.name in DAEMON_MODES:
            await self.send_xunji_speed()
            return
        process = self.process
        if process is None or process.returncode is not None or self.name is None:
            return
        if process.stdin is None:
            return
        params = self.speeds.effective(self.name)
        line = " ".join(f"{key}={value}" for key, value in params.items()) + "\n"
        try:
            process.stdin.write(line.encode("ascii"))
            await asyncio.wait_for(process.stdin.drain(), 1)
        except (OSError, RuntimeError, TimeoutError):
            pass

    async def supervise_daemon(self):
        """循迹跑在守护进程里，这里只做超时看护。"""
        loop = asyncio.get_running_loop()
        name = self.name
        try:
            while loop.time() - self.started <= MODE_MAX_SECONDS:
                await asyncio.sleep(0.5)
            await self.send(f"mode log {name} 超时，自动停车")
            try:
                self.writer.write(b"ONE")
                await self.writer.drain()
            except OSError:
                pass
        except asyncio.CancelledError:
            raise
        finally:
            self.process = None

    async def supervise(self):
        loop = asyncio.get_running_loop()
        process = self.process
        name = self.name
        overdue = False
        await self.send(f"mode state {name} running")
        try:
            while True:
                try:
                    line = await asyncio.wait_for(process.stdout.readline(), 0.5)
                except TimeoutError:
                    line = None
                if line == b"" and process.stdout.at_eof():
                    break
                if line:
                    text = line.decode("utf-8", "replace").strip()
                    if text:
                        await self.send(f"mode log {name} {text}")
                if loop.time() - self.started > MODE_MAX_SECONDS:
                    overdue = True
                    break
        except (ConnectionClosed, OSError):
            pass
        finally:
            if overdue:
                await self.send(f"mode log {name} 超时，自动停车")
                try:
                    process.send_signal(signal.SIGINT)
                except (ProcessLookupError, OSError):
                    pass
            try:
                await asyncio.wait_for(process.wait(), MODE_STOP_GRACE)
            except TimeoutError:
                process.kill()
                try:
                    await asyncio.wait_for(process.wait(), MODE_STOP_GRACE)
                except TimeoutError:
                    pass
            try:
                await self.resume()
            except OSError:
                pass
            self.process = None
            self.name = None
            self.task = None
            await self.send("mode state - idle")

    async def stop(self, send_stop=True):
        if self.name in DAEMON_MODES:
            task, self.task = self.task, None
            if task is not None:
                task.cancel()
                try:
                    await task
                except (asyncio.CancelledError, Exception):
                    pass
            if send_stop:
                try:
                    self.writer.write(b"ONE")
                    await self.writer.drain()
                except OSError:
                    pass
            self.name = None
            await self.send("mode state - idle")
            return
        process = self.process
        if process is None:
            try:
                await self.resume()
            except OSError:
                pass
            await self.send("mode state - idle")
            return
        if process.returncode is None:
            await self.send(f"mode state {self.name} stopping")
            try:
                process.send_signal(signal.SIGINT)
            except (ProcessLookupError, OSError):
                pass
        if self.task is not None:
            try:
                await asyncio.wait_for(asyncio.shield(self.task), MODE_STOP_GRACE * 2)
            except TimeoutError:
                if process.returncode is None:
                    process.kill()
                    try:
                        await asyncio.wait_for(process.wait(), MODE_STOP_GRACE)
                    except TimeoutError:
                        pass
                await asyncio.gather(self.task, return_exceptions=True)


async def forward(ws, writer, alarm, gimbal_session=None, mode=None, camera=None,
                  ir=None, publisher=None, speeds=None):
    loop = asyncio.get_running_loop()

    async def apply_speed():
        if speeds is None or writer is None:
            return
        try:
            writer.write(f"ONV{speeds.data['global']:03d}".encode("ascii"))
            await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
        except (OSError, TimeoutError):
            pass
        if mode is not None:
            try:
                await mode.update_speed()
            except (OSError, TimeoutError):
                pass
    last = loop.time()
    previous = "ONE"
    generation = 0
    release_message = None
    last_sensor_center = 0.0
    while True:
        deadline = last + (SESSION_TIMEOUT if release_message else MOTION_TIMEOUT)
        try:
            msg = await asyncio.wait_for(ws.recv(), max(0, deadline - loop.time()))
        except TimeoutError:
            msg = None
        now = loop.time()
        if now - last >= SESSION_TIMEOUT:
            raise TimeoutError
        if release_message is None and now - last >= MOTION_TIMEOUT:
            if previous != "ONE":
                writer.write(b"ONE")
                await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
                previous = "ONE"
            # Queued commands from before the pause cannot release this interlock.
            generation += 1
            release_message = f"release {generation}"
            if gimbal_session is not None:
                gimbal_session.stop_taunt()
            if alarm.enabled or alarm.beep_pending:
                alarm.silence()
                await ws.send("beep cancelled")
            await ws.send(f"pause {generation}")
        if msg is None:
            continue
        last = now   # 收到任何消息都算活动（gimbal/alarm 等分支不再漏刷新 last）
        if isinstance(msg, str) and msg.startswith("gimbal "):
            action = msg[7:]
            if not gimbal_session or action not in ("status", "left", "right", "up", "down", "center", "taunt"):
                print(f"invalid gimbal action: {action!r}", flush=True)
                raise ValueError
            if release_message is None:
                await gimbal_session.request(action)
            else:
                await ws.send("taunt paused" if action == "taunt" else "gimbal paused")
            continue
        if msg == "beep":
            if release_message is None:
                alarm.request_beep()
            else:
                await ws.send("beep cancelled")
            continue
        if msg in ("alarm on", "alarm off"):
            alarm.request(msg == "alarm on" and release_message is None)
            continue
        if msg == "ping":
            last = now
            await ws.send("pong")
            continue
        if msg in ("avoid on", "avoid off"):
            last = now
            try:
                writer.write(b"ONW" if msg == "avoid on" else b"ONR")
                await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
            except (OSError, TimeoutError):
                pass
            if msg == "avoid on":
                try:
                    import gimbal
                    last_sensor_center = now
                    await asyncio.to_thread(gimbal.center_sensor)
                except (OSError, ImportError):
                    pass
            await ws.send(msg)
            continue
        if msg == "follow off" or msg.startswith("follow on"):
            last = now
            if msg.startswith("follow on"):
                if mode is not None and mode.busy():
                    await ws.send("follow error 请先停止当前模式")
                    continue
                await follow_start(ws, writer, msg[9:].strip())
            else:
                await follow_stop(writer)
                try:
                    await apply_speed()
                except (OSError, TimeoutError):
                    pass
                await ws.send("follow off")
            continue
        if isinstance(msg, str) and msg.startswith("throttle "):
            last = now
            if not FOLLOW["active"]:
                try:
                    value = max(20, min(100, int(msg.split()[1])))
                    writer.write(f"ONV{value:03d}".encode("ascii"))
                    await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
                except (ValueError, IndexError, OSError, TimeoutError):
                    pass
            continue
        if isinstance(msg, str) and (msg in ("mode", "mode stop") or msg.startswith("mode ")):
            last = now
            if release_message is not None:
                await ws.send("mode paused")
                continue
            if mode is None:
                await ws.send("mode error 该端口不支持模式")
                continue
            argument = msg[4:].strip()
            if argument == "stop":
                await mode.stop()
            elif argument:
                if ir is not None:
                    await ir.stop()
                await mode.start(argument)
            else:
                await ws.send("mode error 缺少模式名")
            continue
        if isinstance(msg, str) and msg in ("camera on", "camera off", "camera status"):
            last = now
            if camera is None:
                await ws.send("camera error 该端口不支持摄像头")
                continue
            if msg == "camera status":
                await ws.send("camera " + await camera.status())
            elif msg == "camera off":
                await ws.send("camera " + await camera.stop())
            elif camera.running():
                await ws.send("camera running")
            else:
                await ws.send("camera starting")
                state, error = await camera.start()
                await ws.send("camera " + ("error " + error if error else state))
            continue
        if isinstance(msg, str) and msg == "capture":
            last = now
            if camera is None:
                await ws.send("capture error 该端口不支持拍照")
                continue
            # fswebcam needs ~2.6 s, so it runs in its own task: the control
            # loop keeps answering heartbeats and cannot trip the 1.5 s timeout.
            if camera.capture_task is not None and not camera.capture_task.done():
                await ws.send("capture error 正在拍照")
                continue
            camera.capture_task = asyncio.create_task(capture_and_report(ws, camera))
            continue
        if isinstance(msg, str) and msg == "publish":
            last = now
            if publisher is None:
                await ws.send("publish error 该端口不支持上传")
                continue
            if publisher.busy():
                await ws.send("publish error 正在上传")
                continue
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            if publisher.second == stamp:
                await ws.send("publish error 同一秒内不能重复上传")
                continue
            publisher.second = stamp
            publisher.task = asyncio.create_task(publish_and_report(ws, publisher, stamp))
            continue
        if isinstance(msg, str) and msg.startswith("speed "):
            last = now
            if speeds is None:
                await ws.send("speed error 该端口不支持速度配置")
                continue
            try:
                if msg.startswith("speed set "):
                    speeds.update(json.loads(msg[10:]))
                    await apply_speed()
                elif msg == "speed record":
                    speeds.record()
                elif msg.startswith("speed restore "):
                    speeds.restore(msg[14:].strip())
                    await apply_speed()
                elif msg != "speed get":
                    raise ValueError
            except (ValueError, OSError) as error:
                await ws.send("speed error " + (str(error) or "参数不对"))
                continue
            await ws.send("speed " + json.dumps(speeds.state(), ensure_ascii=False,
                                                separators=(",", ":")))
            continue
        last = now
        if msg == release_message:
            release_message = None
            continue
        if msg not in COMMANDS:
            print(f"invalid command: {msg!r}", flush=True)
            raise ValueError
        if release_message is not None:
            msg = "ONE"
        if FOLLOW["active"]:
            # 颜色跟随接管车轮：忽略手动/心跳运动指令，仍回 ack 维持会话。
            await ws.send("ack " + msg)
            continue
        # 循迹（内建于守护进程）运行中按遥控：立刻退出循迹、转入手动。
        # 这里不发 ONE —— 由守护进程自己判断：避障中则丢弃，否则退出循迹执行。
        if mode is not None and mode.name in DAEMON_MODES:
            await mode.stop(send_stop=False)
        # Repeat movement to refresh the existing C watchdog. One stop suffices.
        if msg != "ONE" or previous != msg:
            if msg != "ONE" and ir is not None:
                await ir.stop()  # the page takes the wheels from the IR remote
            writer.write(msg.encode("ascii"))
            await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
        # 避障开启时：行驶过程中把超声波舵机固定在中间（90°）
        if msg != "ONE" and TELEMETRY.get("on") and TELEMETRY.get("safe", 1) == 1:
            if now - last_sensor_center >= 1.0:
                last_sensor_center = now
                try:
                    import gimbal
                    await asyncio.to_thread(gimbal.center_sensor)
                except (OSError, ImportError):
                    pass
        previous = msg
        await ws.send("ack " + msg)


async def main(port, motor_port, combined_ports=(), ir_program=None):
    if combined_ports:
        import gimbal  # fail at startup if the integrated service lacks its driver
    owner = asyncio.Lock()
    active = {"ws": None}
    camera = Camera()
    publisher = Publisher()
    speeds = Speeds()
    ir = IrRemote(ir_program, motor_port) if ir_program else None

    async def handle(ws):
        # 新连接接管控制权：先关掉旧连接，等它释放 owner 锁
        previous = active.get("ws")
        if previous is not None and previous is not ws:
            try:
                await previous.close(4000, "superseded")
            except Exception:
                pass
        async with owner:
            active["ws"] = ws
            if ir is not None:
                await ir.stop()  # 页面接管：先让红外遥控断开电机服务
            writer = None
            tasks = []
            alarm = Alarm()
            alarm_task = None
            integrated = ws.local_address[1] in combined_ports
            gimbal_session = GimbalSession(ws) if integrated else None
            mode = None
            code, reason = 1000, "disconnected"
            try:
                # 读守护进程的遥测行（T,dist,ir,lcr,mode,avoid,speed）；
                # 对端关闭时 link_down 置位。0.08s 内就关闭说明后台忙/拒绝。
                writer = None

                async def motor_pump(reader, down):
                    buf = b""
                    try:
                        while True:
                            chunk = await reader.read(4096)
                            if not chunk:
                                break
                            buf += chunk
                            while b"\n" in buf:
                                line, buf = buf.split(b"\n", 1)
                                text = line.decode("ascii", "replace").strip()
                                if text.startswith("T,"):
                                    parts = text[2:].split(",")
                                    if len(parts) >= 6:
                                        try:
                                            tele = dict(
                                                on=True,
                                                d=int(parts[0]), ir=int(parts[1]),
                                                s=int(parts[2]), m=int(parts[3]),
                                                a=int(parts[4]), v=int(parts[5]))
                                            if len(parts) >= 7:
                                                tele["safe"] = int(parts[6])
                                            if len(parts) >= 8:
                                                tele["ph"] = int(parts[7])
                                            TELEMETRY.update(tele)
                                        except ValueError:
                                            pass
                    except (ConnectionClosed, OSError):
                        pass
                    finally:
                        TELEMETRY["on"] = False
                        down.set()
                        print("motor pump ended", flush=True)

                for attempt in range(8):
                    link_down = asyncio.Event()
                    try:
                        reader, writer = await asyncio.wait_for(
                            asyncio.open_connection("127.0.0.1", motor_port), 1)
                    except (OSError, TimeoutError):
                        writer = None
                        await asyncio.sleep(0.15)
                        continue
                    try:
                        writer.write(b"ONE")
                        writer.write(f"ONV{speeds.data['global']:03d}".encode("ascii"))
                        await writer.drain()
                    except OSError:
                        pass
                    motor_task = asyncio.create_task(motor_pump(reader, link_down))
                    try:
                        await asyncio.wait_for(link_down.wait(), 0.08)
                    except TimeoutError:
                        pass
                    if link_down.is_set():
                        print(f"motor attempt {attempt}: rejected", flush=True)
                        # 守护进程还连着旧客户端 → 等它退出再重试
                        motor_task.cancel()
                        writer.close()
                        try:
                            await writer.wait_closed()
                        except OSError:
                            pass
                        writer = None
                        await asyncio.sleep(0.15)
                        continue
                    tasks.append(motor_task)
                    break
                if writer is None:
                    print("motor connect failed after retries", flush=True)
                    raise ConnectionError
                await ws.send("ready")
                alarm_task = asyncio.create_task(alarm.run(ws))
                if integrated:
                    mode = ModeRunner(ws, writer, speeds)
                pump = asyncio.create_task(forward(ws, writer, alarm, gimbal_session, mode, camera, ir, publisher, speeds))
                tasks.append(pump)
                done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                if motor_task in done:
                    print("motor task ended -> motor unavailable", flush=True)
                    raise ConnectionError
                pump.result()
            except ConnectionClosed:
                pass
            except TimeoutError:
                code, reason = 4002, "timeout"
            except OSError:
                code, reason = 4003, "motor unavailable"
            except ValueError:
                code, reason = 4004, "invalid command"
            finally:
                print(f"session end: code={code} reason={reason}", flush=True)
                TELEMETRY["on"] = False
                if active.get("ws") is ws:
                    active["ws"] = None
                try:
                    await follow_stop(writer)
                except Exception:
                    pass
                if mode is not None:
                    try:
                        await mode.stop()
                    except (OSError, TimeoutError):
                        pass
                if ir is not None:
                    await ir.start()  # session over: hand the wheels back to the remote
                if gimbal_session is not None:
                    gimbal_session.stop_taunt()
                alarm.closed = True
                alarm.silence()
                for task in tasks:
                    task.cancel()
                if writer is not None:
                    try:
                        writer.write(b"ONE")
                    except OSError:
                        pass
                    finally:
                        writer.close()
                await asyncio.gather(*tasks, return_exceptions=True)
                if alarm_task is not None:
                    await asyncio.gather(alarm_task, return_exceptions=True)
                if gimbal_session and gimbal_session.task:
                    await asyncio.gather(gimbal_session.task, return_exceptions=True)
                await ws.close(code, reason)

    asyncio.create_task(_host_status_loop())
    async with AsyncExitStack() as stack:
        if ir is not None:
            await ir.start()
        ports = ([port] if port is not None else []) + list(combined_ports)
        for listen_port in dict.fromkeys(ports):
            await stack.enter_async_context(serve(
                handle, "0.0.0.0", listen_port,
                process_request=partial(serve_page, combined_ports=combined_ports),
                compression=None, max_size=2048, max_queue=4, close_timeout=1))
        await asyncio.Future()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, help="optional drive-only web port")
    parser.add_argument("--motor-port", type=int, default=2001)
    parser.add_argument("--combined-port", type=int, action="append", default=[],
                        help="integrated remote port (default: 8200 when no web port is specified)")
    parser.add_argument("--ir-program", default=None,
                        help="LIRC remote program started while the page is idle")
    args = parser.parse_args()
    if args.port is None and not args.combined_port:
        args.combined_port = [8200]
    asyncio.run(main(args.port, args.motor_port, args.combined_port, args.ir_program))
