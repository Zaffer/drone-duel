"""What a session is made of: the context a vehicle spawns in, where its streams go, its firmware,
and its physics process (DESIGN.md §3, §6.4).

Every vehicle is a firmware process plus a physics process, joined by that firmware's own
simulator protocol. The firmware adapters (drone_duels.firmware) start and watch the firmware and
read what a ground station would (telemetry, OSD, plans); the physics process
(drone_duels.physics.runner) plays the world to it in lockstep.
"""

import json
import logging
import subprocess
import sys
import threading
from abc import ABC, abstractmethod
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

from drone_duels.content.schema import Location, StartPad, Vehicle, Wind
from drone_duels.ports import SlotPorts
from drone_duels.server.protocol import POSE, VideoSystem

log = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[3]
LOGS = ROOT / "logs"
FIRMWARE_FILES = ROOT / "firmware"
EXTERNAL = ROOT / "external"


class Events(Protocol):
    """Where a running vehicle's streams go: the server's hub, which fans them out to pages."""

    def publish(self, msg: dict[str, Any]) -> None:
        """A server → page message as a dict with its `ch` (drone_duels.server.protocol)."""
        ...

    def publish_pose(self, frame: bytes) -> None:
        """A binary pose frame (protocol.POSE)."""
        ...


class Cancelled(Exception):  # noqa: N818 - a signal to stop, not an error
    """The spawn was overtaken by another session command."""


class FirmwareError(RuntimeError):
    """The firmware did not start, or stopped. The message says what to look at."""


def settings_files(files: Iterable[Path], video: VideoSystem) -> list[Path]:
    """Each settings file, then its video system's beside it, if there is one: chupito.cli,
    then chupito.analog.cli (the OSD for an analog picture) or chupito.digital.cli."""
    out: list[Path] = []
    for path in files:
        out.append(path)
        extra = path.with_name(f"{path.stem}.{video}{path.suffix}")
        if extra.exists():
            out.append(extra)
    return out


@dataclass(frozen=True)
class SpawnContext:
    vehicle: Vehicle
    location: Location
    pad: StartPad
    ground_alt_m: float
    """The ground at the pad, m above sea level."""
    ports: SlotPorts
    video: VideoSystem
    wind: Wind
    workdir: Path
    """The firmware's own directory for this vehicle and slot, kept between spawns."""
    cancel: threading.Event

    @property
    def origin(self) -> tuple[float, float, float]:
        return (self.pad.at[0], self.pad.at[1], self.ground_alt_m)

    def check(self) -> None:
        if self.cancel.is_set():
            raise Cancelled()

    def firmware_file(self, name: str) -> Path:
        return FIRMWARE_FILES / name


class PhysicsProcess:
    """The physics, a child process (drone_duels.physics.runner), and the UDP pair to it: control
    in, pose, dynamics and status out."""

    def __init__(self, ctx: SpawnContext, events: Events) -> None:
        self.ctx = ctx
        self.events = events
        self.status: dict[str, Any] = {}
        self.proc: subprocess.Popen[bytes] | None = None
        self._sock: Any = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._status_changed = threading.Condition()

    def start(self) -> None:
        import socket

        ctx = self.ctx
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", ctx.ports.physics_state))
        sock.settimeout(0.2)
        self._sock = sock
        lat, lon, alt = ctx.origin
        args = [
            sys.executable,
            "-m",
            "drone_duels.physics.runner",
            "--kind",
            ctx.vehicle.physics.kind,
            "--airframe",
            ctx.vehicle.physics.airframe,
            "--slot",
            str(ctx.ports.slot),
            "--origin",
            f"{lat:.8f},{lon:.8f},{alt:.2f}",
            "--heading",
            f"{ctx.pad.heading_deg:.1f}",
            "--wind",
            ctx.wind.model_dump_json(),
            "--firmware",
            ctx.vehicle.firmware.kind,
        ]
        if (payload := ctx.vehicle.payload) is not None:
            args += ["--payload", payload.model_dump_json()]
        ctx.workdir.mkdir(parents=True, exist_ok=True)
        out = (ctx.workdir / "physics.log").open("ab")
        log.info("physics: %s", " ".join(args))
        self.proc = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT, cwd=ROOT)
        self._thread = threading.Thread(target=self._receive, name="physics-rx", daemon=True)
        self._thread.start()

    def send(self, msg: dict[str, Any]) -> None:
        if self._sock is None:
            return
        data = json.dumps(msg, separators=(",", ":")).encode()
        try:
            self._sock.sendto(data, ("127.0.0.1", self.ctx.ports.physics_control))
        except OSError:
            pass

    def wait_status(self, done: Callable[[dict[str, Any]], bool], timeout: float) -> bool:
        """Wait until the physics' last status satisfies `done`."""
        import time

        deadline = time.monotonic() + timeout
        with self._status_changed:
            while not done(self.status):
                left = deadline - time.monotonic()
                if left <= 0 or self.ctx.cancel.is_set() or not self.alive():
                    return False
                self._status_changed.wait(min(left, 0.2))
        return True

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def stop(self) -> None:
        self.send({"t": "stop"})
        self._stop.set()
        if self.proc is not None:
            try:
                self.proc.wait(2)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    self.proc.wait(3)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
        if self._thread:
            self._thread.join(1)
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def _receive(self) -> None:
        sock = self._sock
        while not self._stop.is_set():
            try:
                data = sock.recv(65536)
            except TimeoutError:
                continue
            except OSError:
                return
            if data[:1] == b"P" and len(data) == 1 + POSE.size:
                self.events.publish_pose(data[1:])
                continue
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            kind = msg.pop("t", None)
            if kind == "status":
                said = ("phase", "connected", "damage")
                changed = any(msg.get(k) != self.status.get(k) for k in said)
                with self._status_changed:
                    self.status = msg
                    self._status_changed.notify_all()
                if changed:
                    self.events.publish(
                        {"ch": "physics", "phase": str(msg.get("phase", "")),
                         "connected": bool(msg.get("connected")),
                         "damage": msg.get("damage")}
                    )
            elif kind == "dynamics":
                self.events.publish({"ch": "dynamics", "data": msg})
            elif kind == "log":
                self.events.publish(
                    {"ch": "log", "level": msg.get("level", "info"), "source": "physics",
                     "text": msg.get("text", "")}
                )


class Firmware(ABC):
    """A flight controller's SITL: start it against the physics, wait until it is ready to arm,
    feed it the pilot's sticks, and read what a ground station would."""

    name: str = "firmware"
    resets_in_place: bool = False
    """A reset moves only the physics back to the start and leaves this firmware running. Not
    for ArduPilot: its EKF does not take the vehicle jumping, so it boots again."""

    def __init__(self, ctx: SpawnContext, events: Events, physics: PhysicsProcess) -> None:
        self.ctx = ctx
        self.events = events
        self.physics = physics

    @abstractmethod
    def start(self) -> None:
        """Start the firmware (and anything it needs, such as mavlink-router)."""

    @abstractmethod
    def wait_ready(self, step: Callable[[str], None]) -> None:
        """Block until it could arm (or raise FirmwareError, or Cancelled via ctx.check()).
        `step` reports progress for the page ("waiting for GPS")."""

    @abstractmethod
    def send_rc(self, us: Sequence[int]) -> None:
        """The pilot's channels, from channel 1, µs. Called at the radio's rate (250 Hz)."""

    @abstractmethod
    def rc_lost(self) -> None:
        """The radio went quiet (the page is gone): behave as a receiver that lost its link."""

    def configurator_port(self) -> int | None:
        """The TCP port its own configurator talks to (MSP and the CLI, as a board's USB port
        carries), for the server to bridge the page to (DESIGN.md §6.6). None: it has none
        here."""
        return None

    def configurator_closed(self) -> None:  # noqa: B027 - a hook: most have nothing to do
        """The page's configurator has been on that port, and gone: what it saved may be kept
        now."""

    def forget_tune(self, keep_first: bool = False) -> None:  # noqa: B027 - a hook
        """The player's own settings are being changed from outside (put back to the game's,
        or added to from a dump): keep no more of them from this run. `keep_first`: but what
        this run has saved so far, first."""

    def set_video(self, video: VideoSystem) -> bool:
        """Take another video system's OSD grid while running. False when this firmware takes it
        only at boot: the session then respawns the vehicle."""
        return False

    def reset_in_place(self) -> None:  # noqa: B027 - a hook: most have nothing to do
        """The physics is going back to the start under it (`resets_in_place` only): stop
        flying itself, and let go of anything that would fly it off the pad again."""

    def hover(self, height_m: float) -> None:
        """Fly itself, as a ground station would fly it: take off from the pad and hold
        `height_m` above it (or go to that height, if up). Returns at once; the flying goes on
        on a thread of its own, and a later hover or land overtakes it. Not every firmware
        can: this one says so."""
        self._cannot_fly_itself()

    def land(self) -> None:
        """Land where it is, as a ground station would ask (see `hover`)."""
        self._cannot_fly_itself()

    def go(
        self,
        point: tuple[float, float, float],
        vel_ned: tuple[float, float, float] | None,
        yaw_deg: float | None,
    ) -> None:
        """Up and flying itself (after `hover`): on along a path, a point on it (lat, lon, m
        above the pad) with the path's velocity there, sent a few times a second
        (protocol.TargetMsg "go"). At once, on the caller's thread. Not every firmware can: this
        one says so, once."""
        if not getattr(self, "_said_cannot_go", False):
            self._said_cannot_go = True
            self._cannot_fly_itself()

    def path(self, points: Sequence[tuple[float, float]], height_m: float) -> None:
        """Up and flying itself (after `hover`): round and round `points` (lat, lon) at
        `height_m` above the pad, as a mission of its own (protocol.TargetMsg "path"), until a
        hover or a land overtakes it. Returns at once. Not every firmware can: this one says
        so, once."""
        if not getattr(self, "_said_cannot_path", False):
            self._said_cannot_path = True
            self._cannot_fly_itself()

    def _cannot_fly_itself(self) -> None:
        log.warning("%s cannot fly itself here", self.name)
        self.events.publish(
            {"ch": "log", "level": "warn", "source": "session",
             "text": f"{self.name} cannot fly itself here"}
        )

    @abstractmethod
    def alive(self) -> bool: ...

    @abstractmethod
    def stop(self) -> None:
        """Stop it and every thread reading it. Safe to call twice."""


class NoFirmware(Firmware):
    """A vehicle without a flight controller (the truck): nothing to start."""

    name = "none"

    def start(self) -> None:
        pass

    def wait_ready(self, step: Callable[[str], None]) -> None:
        pass

    def send_rc(self, us: Sequence[int]) -> None:
        pass

    def rc_lost(self) -> None:
        pass

    def set_video(self, video: VideoSystem) -> bool:
        return True  # no OSD

    def alive(self) -> bool:
        return True

    def stop(self) -> None:
        pass
