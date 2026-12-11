"""Task 26 phone remote for the drive motors and music alarm."""

import argparse
import asyncio
import json
import signal
import threading
from contextlib import AsyncExitStack
from functools import partial
from http import HTTPStatus
from pathlib import Path

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response


PAGE = Path(__file__).with_name("index.html").read_bytes()
COMMANDS = {"ONA", "ONB", "ONC", "OND", "ONE", "ONM", "ONN", "ONO", "ONP",
            "ONQ", "ONS", "ONT"}
MOTION_TIMEOUT = 0.45
SESSION_TIMEOUT = 1.5
PLAYER = Path(__file__).with_name("alarm_music").resolve()


async def serve_page(connection, request, *, combined_ports=()):
    combined = connection.local_address[1] in combined_ports
    if request.path == "/control":
        if request.headers.get("Origin") != "http://" + request.headers.get("Host", ""):
            return connection.respond(HTTPStatus.FORBIDDEN, "Origin mismatch\n")
        return None
    if combined and request.path == "/state":
        import gimbal
        try:
            pan, tilt = await asyncio.to_thread(gimbal.execute, "status")
            return Response(200, "OK", Headers({"Content-Type": "application/json",
                            "Cache-Control": "no-store"}), json.dumps({"pan": pan, "tilt": tilt}).encode())
        except (OSError, gimbal.NeedsCenter):
            return connection.respond(HTTPStatus.SERVICE_UNAVAILABLE, "Position unavailable\n")
    if request.path != "/":
        return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
    body = PAGE.replace(b"<body>", b'<body class="combined">', 1) if combined else PAGE
    headers = Headers({
        "Content-Type": "text/html; charset=utf-8",
        "Content-Length": str(len(body)),
        "Cache-Control": "no-store",
        "X-Frame-Options": "DENY",
    })
    return Response(200, "OK", headers, body)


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


async def forward(ws, writer, alarm, gimbal_session=None):
    loop = asyncio.get_running_loop()
    last = loop.time()
    previous = "ONE"
    generation = 0
    release_message = None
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
        if isinstance(msg, str) and msg.startswith("gimbal "):
            action = msg[7:]
            if not gimbal_session or action not in ("status", "left", "right", "up", "down", "center", "taunt"):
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
        last = now
        if msg == release_message:
            release_message = None
            continue
        if msg not in COMMANDS:
            raise ValueError
        if release_message is not None:
            msg = "ONE"
        # Repeat movement to refresh the existing C watchdog. One stop suffices.
        if msg != "ONE" or previous != msg:
            writer.write(msg.encode("ascii"))
            await asyncio.wait_for(writer.drain(), MOTION_TIMEOUT)
        previous = msg
        await ws.send("ack " + msg)


async def main(port, motor_port, combined_ports=()):
    if combined_ports:
        import gimbal  # fail at startup if the integrated service lacks its driver
    owner = asyncio.Lock()

    async def handle(ws):
        if owner.locked():
            await ws.close(4001, "busy")
            return
        async with owner:
            writer = None
            tasks = []
            alarm = Alarm()
            alarm_task = None
            gimbal_session = GimbalSession(ws) if ws.local_address[1] in combined_ports else None
            code, reason = 1000, "disconnected"
            try:
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection("127.0.0.1", motor_port), 1)
                writer.write(b"ONE")
                await writer.drain()
                # The C server closes a second connection immediately.
                peer = asyncio.create_task(reader.read(1))
                tasks.append(peer)
                if (await asyncio.wait([peer], timeout=0.08))[0]:
                    raise ConnectionError
                await ws.send("ready")
                alarm_task = asyncio.create_task(alarm.run(ws))
                pump = asyncio.create_task(forward(ws, writer, alarm, gimbal_session))
                tasks.append(pump)
                done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                if peer in done:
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

    async with AsyncExitStack() as stack:
        ports = ([port] if port is not None else []) + list(combined_ports)
        for listen_port in dict.fromkeys(ports):
            await stack.enter_async_context(serve(
                handle, "0.0.0.0", listen_port,
                process_request=partial(serve_page, combined_ports=combined_ports),
                compression=None, max_size=32, max_queue=4, close_timeout=1))
        await asyncio.Future()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, help="optional drive-only web port")
    parser.add_argument("--motor-port", type=int, default=2001)
    parser.add_argument("--combined-port", type=int, action="append", default=[],
                        help="integrated remote port (default: 8200 when no web port is specified)")
    args = parser.parse_args()
    if args.port is None and not args.combined_port:
        args.combined_port = [8200]
    asyncio.run(main(args.port, args.motor_port, args.combined_port))
