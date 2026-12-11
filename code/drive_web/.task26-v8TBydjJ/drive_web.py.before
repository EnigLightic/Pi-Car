"""Serve the browser remote and forward its commands to the task 24 motor server."""

import argparse
import asyncio
from http import HTTPStatus
from pathlib import Path

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed
from websockets.http11 import Response


PAGE = Path(__file__).with_name("index.html").read_bytes()
COMMANDS = {"ONA", "ONB", "ONC", "OND", "ONE"}
MOTION_TIMEOUT = 0.45
SESSION_TIMEOUT = 1.5


def serve_page(connection, request):
    if request.path == "/control":
        if request.headers.get("Origin") != "http://" + request.headers.get("Host", ""):
            return connection.respond(HTTPStatus.FORBIDDEN, "Origin mismatch\n")
        return None
    if request.path != "/":
        return connection.respond(HTTPStatus.NOT_FOUND, "Not found\n")
    headers = Headers({
        "Content-Type": "text/html; charset=utf-8",
        "Content-Length": str(len(PAGE)),
        "Cache-Control": "no-store",
        "X-Frame-Options": "DENY",
    })
    return Response(200, "OK", headers, PAGE)


async def forward(ws, writer):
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
            await ws.send(f"pause {generation}")
        if msg is None:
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


async def main(port, motor_port):
    owner = asyncio.Lock()

    async def handle(ws):
        if owner.locked():
            await ws.close(4001, "busy")
            return
        async with owner:
            writer = None
            tasks = []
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
                pump = asyncio.create_task(forward(ws, writer))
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
                await ws.close(code, reason)

    async with serve(handle, "0.0.0.0", port, process_request=serve_page,
                     compression=None, max_size=32, max_queue=4, close_timeout=1):
        await asyncio.Future()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--motor-port", type=int, default=2001)
    args = parser.parse_args()
    asyncio.run(main(args.port, args.motor_port))
