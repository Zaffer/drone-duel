"""The firmware's own configurator, in the page (DESIGN.md §6.6).

Betaflight's configurator is a static web app (scripts/setup-configurator.sh builds it,
unchanged). The server serves it under /configurator/betaflight/ and the page shows it in a
frame, with the address of `bridge` to connect to: a WebSocket carrying the bytes of the
firmware's configurator port (UART1, MSP and the CLI: session.base.Firmware.configurator_port),
as the configurator's own link to a SITL does through a proxy.

Two things are put into its index.html as it is served (`index_html`): the mark by which it
knows it is served by a device and reached over a WebSocket only (it then asks for no serial
port and installs no service worker), and its settings' defaults here, where it has none of its
own yet: no first-run dialog, the dark theme, no statistics sent, and Auto-Connect on, with which
it connects again by itself after a reboot.

The web version (DESIGN.md §18) has no server to bridge anything: `copy` puts the same build
beside its page, with one script more in its index.html, which stands in for the WebSocket and
carries the bytes to the flight controller in the page's worker (web/src/sim/session.ts).

A board in its CLI answers no MSP, and stays there until it is told to leave or loses power. The
configurator leaves it as its CLI tab closes; a frame closed on that tab never does. So the
bridge watches for Betaflight's CLI and, when the page goes with it still open, leaves it as the
configurator would: `exit`, which reboots (drone_duels.firmware.betaflight starts it again).
"""

import asyncio
import contextlib
import logging
import shutil
from pathlib import Path

from fastapi import WebSocket, WebSocketDisconnect

log = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[3]
BETAFLIGHT = ROOT / "external" / "betaflight-configurator" / "src" / "dist"
"""Betaflight's configurator, built (scripts/setup-configurator.sh)."""

SUBPROTOCOL = "binary"
"""What the configurator's WebSocket link asks for."""
CLI_ENTERED = b"Entering CLI Mode"
"""Betaflight's greeting as its CLI opens (cli/cli.c)."""
CLI_EXIT = b"\rexit\r"
"""Leave the CLI: a line of its own, whatever was half typed."""
CLI_EXIT_S = 5.0
"""How long the firmware may take to leave its CLI and drop the link."""
TRY_AGAIN = 1013

_HEAD = """<meta name="bf-transport" content="websocket">
<script>
// drone-duels: defaults for the configurator's settings, where it has none yet.
for (const [key, value] of [
    ["firstRun", true],
    ["darkTheme", 0],
    ["analyticsOptOut", true],
    ["autoConnect", true],
]) {
    try {
        if (localStorage.getItem(key) === null) {
            localStorage.setItem(key, JSON.stringify({ [key]: value }));
        }
    } catch {}
}
</script>
"""


def index_html(html: str, script: str | None = None) -> str:
    """The configurator's index.html as the game serves it (the module's docstring). `script`:
    one more to run before its own, by its address from that page (the web version's stand-in
    for the WebSocket: web/src/configurator-socket.ts)."""
    extra = f'<script src="{script}"></script>\n' if script else ""
    at = html.index("<head>") + len("<head>")
    return html[:at] + "\n" + _HEAD + extra + html[at:]


NOT_COPIED = ("sw.js", "workbox-*.js", "_redirects", ".built")
"""Of its build, what a copy served from a folder of another page does without: its service
worker (it installs none when a device serves it) and a host's redirects."""


def copy(out: Path, script: str, dist: Path = BETAFLIGHT) -> None:
    """The configurator's build, copied to `out` for a static host (the web version), its
    index.html as `index_html` makes it, with `script`."""
    shutil.copytree(dist, out, dirs_exist_ok=True, ignore=shutil.ignore_patterns(*NOT_COPIED))
    (out / "index.html").write_text(index_html((dist / "index.html").read_text(), script))


def built(dist: Path = BETAFLIGHT) -> bool:
    return (dist / "index.html").exists()


INAV = ROOT / "external" / "inav-configurator" / "dist"
"""INAV's configurator, built as a web page from its Electron app's own window
(scripts/setup-inav-configurator.sh). The web version's only: it has no WebSocket link, so the
server has nothing to bridge it with."""


def copy_inav(out: Path, script: str, dist: Path = INAV) -> None:
    """INAV's configurator, copied to `out` for the web version, with `script` run before its
    own in its index.html: the stand-in for Electron's side of it (web/src/
    inav-configurator-shim.ts), which reaches the flight controller in the page's worker."""
    shutil.copytree(dist, out, dirs_exist_ok=True, ignore=shutil.ignore_patterns(".built"))
    html = (dist / "index.html").read_text()
    at = html.index("<head>") + len("<head>")
    (out / "index.html").write_text(
        html[:at] + f'\n<script src="{script}"></script>\n' + html[at:]
    )


class CliWatch:
    """Whether the firmware is in its CLI, from the bytes it sends: in from its greeting, until
    the link to it closes (it reboots as it leaves)."""

    def __init__(self) -> None:
        self.open = False
        self._tail = b""

    def feed(self, data: bytes) -> None:
        seen = self._tail + data
        if CLI_ENTERED in seen:
            self.open = True
        self._tail = seen[-(len(CLI_ENTERED) - 1) :]


async def bridge(ws: WebSocket, port: int | None) -> None:
    """The configurator's WebSocket to the firmware's configurator port, bytes both ways, until
    either side closes. Refused (to try again: the configurator does, through a reboot) while
    there is no firmware listening."""
    if port is None:
        await ws.close(code=TRY_AGAIN)
        return
    try:
        reader, writer = await asyncio.open_connection("127.0.0.1", port)
    except OSError:
        await ws.close(code=TRY_AGAIN)
        return
    asked = ws.scope.get("subprotocols") or []
    await ws.accept(subprotocol=SUBPROTOCOL if SUBPROTOCOL in asked else None)
    cli = CliWatch()
    firmware_closed = False

    async def up() -> None:
        while True:
            message = await ws.receive()
            if message["type"] == "websocket.disconnect":
                return
            data = message.get("bytes") or (message.get("text") or "").encode()
            if data:
                writer.write(data)
                await writer.drain()

    async def down() -> None:
        nonlocal firmware_closed
        while data := await reader.read(65536):
            cli.feed(data)
            await ws.send_bytes(data)
        firmware_closed = True

    tasks = [asyncio.create_task(up()), asyncio.create_task(down())]
    try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
    finally:
        for task in tasks:
            task.cancel()
        for task in tasks:
            with contextlib.suppress(asyncio.CancelledError, OSError, WebSocketDisconnect,
                                     RuntimeError):
                await task
        if cli.open and not firmware_closed:
            log.info("the configurator went with the CLI open: leaving it (a reboot)")
            # The link stays up until the firmware drops it: it waits to have said goodbye, and
            # into a closed link it would wait for ever.
            with contextlib.suppress(OSError, TimeoutError):
                writer.write(CLI_EXIT)
                await writer.drain()
                async with asyncio.timeout(CLI_EXIT_S):
                    while await reader.read(65536):
                        pass
        writer.close()
        with contextlib.suppress(OSError):
            await writer.wait_closed()
        with contextlib.suppress(RuntimeError, WebSocketDisconnect):
            await ws.close()
