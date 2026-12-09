"""The wing's reference flight, for the web version's port of its flight model (DESIGN.md §18).

`wing_reference_flight()` flies the TBS Chupito (physics.wing, airframe.CHUPITO) through the X-Plane
layer INAV talks to (bridges.xplane.XPlaneServer, its sockets and thread left unstarted): INAV's
outputs in (the throttle ratio and the three yoke ratios), a tick at a time, as `_run` does one
(`substeps` physics steps of a millisecond on INAV's 4 ms tick, the ground found once a tick),
and every dataref INAV reads out. Through `wing_script`: in the hand at the pad while INAV starts
(its motor output -1), throttle up, the throw, a climb, elevon pushes each way in roll and pitch,
a stall at full up elevon and its recovery, then the motor off and a glide down onto the ground,
sliding to rest; and back in the hand. The radio's link drops for a moment on the way. Where
the script holds a bank or a pitch, INAV's outputs are a stand-in's for its ANGLE mode
(`_angle`, on the readings), in whole microseconds; they are recorded tick by tick, so the port
replays them rather than flying the stand-in again.

The air is a steady wind (the aircraft's `wind`, no Weather): the turbulence draws Python's own
random numbers, which the page's weather (web/src/sim/weather.ts) does not. The ground slopes
gently (`ground_alt`), so the ground under the wing is found as it flies.

web/src/sim/wing/ is the port; web/test/sim-wing.test.ts flies it through the same script and
holds it to this flight's samples. `write()` (or `uv run python -m drone_duels.webdata_wing`)
writes web/test/fixtures/wing-flight.json.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from drone_duels.bridges.xplane import THROTTLE, YOKES, XPlaneServer
from drone_duels.physics.wing.aircraft import Aircraft
from drone_duels.physics.wing.airframe import CHUPITO

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / "web" / "test" / "fixtures" / "wing-flight.json"

WING_ORIGIN = (43.63093, -79.38945, 77.0)
WING_HEADING = 250.0
WING_WIND = (1.5, -2.0, 0.0)
"""NED, m/s: from the south-east, about 2.5 m/s."""
GROUND_SLOPE = (2000.0, 700.0)
"""The ground's rise, m per degree of latitude north and of longitude west (`ground_alt`)."""
WING_EVERY = 50
"""INAV ticks (4 ms) between the samples."""

NEUTRAL = (1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000)
ARMED = (1500, 1500, 1600, 1500, 2000, 1000, 1000, 1000)
"""The pilot's radio, AETR then four switches, µs: as it might be. INAV's outputs (the stand-in's,
`_angle`) are what fly the wing here; the sticks are only read back."""

Servos = tuple[int, int, int]
"""INAV's three servo outputs (X-Plane's roll, pitch and heading yokes), µs off 1500: a yoke's
ratio is its servo's over 500."""

ROLL_GAIN, ROLL_DAMPING = 0.025, 0.0025
"""The stand-in's elevon roll (-1..1) per degree off its bank, and per deg/s of roll rate."""
PITCH_GAIN, PITCH_DAMPING = 0.03, 0.003
PITCH_TRIM = 0.08
GLIDE_AGL, FLARE_AGL = 12.0, 1.2
"""Landing, below these, m, the stand-in eases from its dive to its glide, and then flares."""


def ground_alt(lat: float, lon: float) -> float:
    """The ground's height above sea level, m: the pad's, rising gently to the north and west
    (about 1.8 % and 0.6 %)."""
    north, west = GROUND_SLOPE
    return WING_ORIGIN[2] + north * (lat - WING_ORIGIN[0]) - west * (lon - WING_ORIGIN[1])


def _servo(x: float) -> int:
    return round(max(-1.0, min(1.0, x)) * 500)


def elevons(roll: float, pitch: float) -> Servos:
    """INAV's servos for elevon `roll` (right +) and `pitch` (up +), -1..1, as TBS's mix gives
    them (bridges.xplane.ElevonMap): servo 1 the left elevon, its trailing edge up with more
    microseconds; servo 2 the right, down with more."""
    return (_servo(pitch - roll), _servo(-pitch - roll), 0)


def _angle(readings: dict[str, float], roll: float, pitch: float) -> Servos:
    """A stand-in for INAV's ANGLE mode, from what INAV reads: the elevons that hold a bank of
    `roll` and a pitch of `pitch` degrees."""
    phi = readings["sim/flightmodel/position/phi"]
    theta = readings["sim/flightmodel/position/theta"]
    p = readings["sim/flightmodel/position/P"]
    q = readings["sim/flightmodel/position/Q"]
    return elevons(
        ROLL_GAIN * (roll - phi) - ROLL_DAMPING * p,
        PITCH_TRIM + PITCH_GAIN * (pitch - theta) - PITCH_DAMPING * q,
    )


@dataclass(frozen=True)
class Segment:
    """`ticks` of INAV's ticks at `throttle` (X-Plane's ratio), its elevons either held
    (`elevons`: roll, pitch, -1..1) or the stand-in's (`angle`: bank, pitch, deg; `land`: the
    dive's pitch, the glide's below GLIDE_AGL, the flare's below FLARE_AGL), the radio's `sticks`
    (None: its link lost), and an `event` ("throw", "reset") as it starts."""

    ticks: int
    throttle: float
    elevons: tuple[float, float] | None = None
    angle: tuple[float, float] | None = None
    land: tuple[float, float, float] | None = None
    sticks: tuple[int, ...] | None = ARMED
    event: str | None = None

    def servos(self, readings: dict[str, float]) -> Servos:
        if self.elevons is not None:
            return elevons(*self.elevons)
        if self.angle is not None:
            return _angle(readings, *self.angle)
        assert self.land is not None
        dive, glide, flare = self.land
        agl = readings["sim/flightmodel/position/y_agl"]
        return _angle(
            readings, 0.0, flare if agl < FLARE_AGL else glide if agl < GLIDE_AGL else dive
        )


def wing_script() -> list[Segment]:
    """The reference flight."""
    level = (0.0, 4.0)
    return [
        Segment(200, -1.0, elevons=(0.0, 0.0), sticks=NEUTRAL),  # INAV starting: its motor -1
        Segment(100, 0.0, elevons=(0.0, 0.0), sticks=NEUTRAL),
        Segment(150, 0.65, angle=(0.0, 20.0)),  # armed, the motor spinning up in the hand
        Segment(375, 0.65, angle=(0.0, 15.0), event="throw"),  # thrown, and away
        Segment(500, 0.8, angle=(0.0, 14.0)),  # the climb
        Segment(75, 0.6, elevons=(0.6, 0.05)),  # roll right,
        Segment(150, 0.6, elevons=(-0.6, 0.05)),  # left,
        Segment(75, 0.6, elevons=(0.6, 0.05)),  # right again
        Segment(250, 0.6, angle=level),
        Segment(60, 0.6, elevons=(0.0, -0.4)),  # pitch down,
        Segment(120, 0.6, elevons=(0.0, 0.5)),  # up,
        Segment(60, 0.6, elevons=(0.0, -0.4)),  # down again
        Segment(150, 0.6, angle=level, sticks=None),  # the radio's link lost a moment
        Segment(250, 0.6, angle=level),
        Segment(750, 0.0, elevons=(0.0, 1.0)),  # the motor off, full up elevon: the stall
        Segment(500, 0.6, angle=(0.0, 0.0)),  # let go, power on: the recovery
        Segment(250, 0.4, angle=level),
        Segment(4000, 0.0, land=(-20.0, -6.0, 2.0)),  # the motor off: down onto the ground, to rest
        Segment(100, 0.0, elevons=(0.0, 0.0), sticks=NEUTRAL, event="reset"),  # back in the hand
    ]


def _tick(server: XPlaneServer) -> None:
    """One of INAV's ticks, as XPlaneServer._run steps one, without its socket."""
    server._run_commands()
    controls = server._controls()
    ground_down = server._ground_down()
    period = 1 / server.rate
    dt = period / server.substeps
    for i in range(server.substeps):
        last = i == server.substeps - 1
        server.aircraft.step(controls, dt, ground_down, detail=last)
    server.time += period


def _airframe() -> dict[str, Any]:
    """The Chupito as physics.wing derives it, to hold the port's derivation to: the strips, the
    vortex lattice's answer, the pod's drag."""
    wing = CHUPITO.wing
    return {
        "strips": [
            {
                "quarter_chord": list(s.quarter_chord),
                "forward": list(s.forward),
                "up": list(s.up),
                "chord": s.chord,
                "width": s.width,
                "elevon": s.elevon,
                "elevon_fraction": s.elevon_fraction,
                "flap_lift": s.section.flap_lift,
                "flap_moment": s.section.flap_moment,
            }
            for s in wing.strips
        ],
        "loading": [list(row) for row in wing.loading],
        "body_cd": wing.body_cd,
        "body_volume": wing.body_volume,
        "disc_area": CHUPITO.power_train.disc_area,
    }


def _state(server: XPlaneServer, tick: int, readings: dict[str, float]) -> dict[str, Any]:
    ac = server.aircraft
    b = ac.body
    p = ac.power
    return {
        "tick": tick,
        "time": server.time,
        "phase": ac.phase.value,
        "position": list(b.position),
        "velocity": list(b.velocity),
        "attitude": list(b.attitude),
        "rates": list(b.rates),
        "elevons": list(ac.elevons),
        "specific_force": list(ac.specific_force),
        "air": [ac.air.airspeed, ac.air.alpha, ac.air.beta, ac.air.dynamic_pressure],
        "power": [
            p.omega,
            p.thrust,
            p.torque,
            p.pack_voltage,
            p.pack_current,
            p.polarization,
            p.used_mah,
        ],
        "attached": list(ac.flow.attached),
        "impact": list(ac.impact),
        "readings": list(readings.values()),
    }


def wing_reference_flight() -> dict[str, Any]:
    """The Chupito flown through `wing_script` behind the X-Plane layer, a tick at a time, INAV's
    outputs given before each from the readings after the last. `ticks`: INAV's outputs each
    tick, run-length: [ticks, the throttle ratio, its three servos µs off 1500 (Servos)];
    `events` and `sticks`: [tick, what] from that tick on; `samples`: every WING_EVERY-th tick's
    state, and the readings INAV got after it (the `datarefs`, in order)."""
    aircraft = Aircraft(CHUPITO, heading=math.radians(WING_HEADING), wind=WING_WIND)
    radio: list[tuple[int, ...] | None] = [NEUTRAL]
    server = XPlaneServer(aircraft, WING_ORIGIN, rc=lambda: radio[0], ground=ground_alt)
    readings = server.readings()
    ticks: list[list[float]] = []
    events: list[list[Any]] = []
    sticks: list[list[Any]] = []
    samples: list[dict[str, Any]] = []
    tick = 0
    for segment in wing_script():
        if segment.event == "throw":
            server.throw()
        elif segment.event == "reset":
            server.reset()
        if segment.event is not None:
            events.append([tick, segment.event])
        if segment.sticks != radio[0] or not sticks:
            radio[0] = segment.sticks
            sticks.append([tick, None if segment.sticks is None else list(segment.sticks)])
        for _ in range(segment.ticks):
            servos = segment.servos(readings)
            server.outputs[THROTTLE] = segment.throttle
            for name, us in zip(YOKES, servos, strict=True):
                server.outputs[name] = us / 500
            given = [segment.throttle, *servos]
            if ticks and ticks[-1][1:] == given:
                ticks[-1][0] += 1
            else:
                ticks.append([1, *given])
            _tick(server)
            readings = server.readings()
            tick += 1
            if tick % WING_EVERY == 0:
                samples.append(_state(server, tick, readings))
    return {
        "origin": list(WING_ORIGIN),
        "heading_deg": WING_HEADING,
        "wind": list(WING_WIND),
        "ground_slope": list(GROUND_SLOPE),
        "rate": server.rate,
        "substeps": server.substeps,
        "datarefs": list(readings),
        "ticks": ticks,
        "events": events,
        "sticks": sticks,
        "airframe": _airframe(),
        "samples": samples,
    }


def generated() -> dict[Path, str]:
    return {FIXTURE: json.dumps(wing_reference_flight()) + "\n"}


def write() -> None:
    for path, text in generated().items():
        path.write_text(text)


if __name__ == "__main__":
    write()
