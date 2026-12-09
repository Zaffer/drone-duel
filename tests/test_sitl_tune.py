"""The player's own Betaflight settings, kept for real (DESIGN.md §6.6): a rate set and saved in
Betaflight's CLI, on the port its configurator uses, is told from the game's settings, outlives
the eeprom being typed afresh (the video system changed), and goes when the game's are asked
back. Slot 6, clear of the other vehicles' tests."""

import socket
import time
from pathlib import Path

import pytest
from test_sitl_quad import Recorder, wait_for

from drone_duels.content.store import load
from drone_duels.firmware import betaflight, tune
from drone_duels.firmware.betaflight import BINARY, Betaflight
from drone_duels.session.base import Events, Firmware, PhysicsProcess, SpawnContext
from drone_duels.session.session import Session, make_firmware

pytestmark = [
    pytest.mark.sitl,
    pytest.mark.skipif(not BINARY.exists(), reason="no Betaflight SITL: scripts/setup.sh"),
]

SLOT = 6
VEHICLE = "quad5-betaflight"
RATE = "set roll_srate = 55"
THEIR_DUMP = """# diff all
defaults nosave
board_name SPEEDYBEEF7V3
resource MOTOR 1 B06
feature -GPS
serial 0 64 115200 57600 0 115200
aux 0 0 1 1300 2100 0 0
set gyro_lpf1_static_hz = 200
set serialrx_provider = CRSF
profile 0
set no_such_setting = 3
profile 1
set p_pitch = 61
profile 0
rateprofile 0
set roll_srate = 77
rateprofile 0
save
"""


def cli(port: int, *lines: str) -> str:
    """Type `lines` into Betaflight's CLI on `port`; what it said until it went quiet or left."""
    said = b""
    with socket.create_connection(("127.0.0.1", port), timeout=5) as sock:
        sock.settimeout(1.0)
        for line in ("#", *(f"{text}\r\n" for text in lines)):
            sock.sendall(line.encode())
            try:
                while data := sock.recv(65536):
                    said += data
            except (TimeoutError, ConnectionError):
                pass
    return said.decode(errors="replace")


def respawned(session: Session, events: Recorder, since: int) -> None:
    def ready_again() -> bool:
        states = [m["state"] for m in events.of("status")[since:]]
        return "starting" in states and states[-1] in ("ready", "failed")

    wait_for("its start again", ready_again, 120)
    assert session.state == "ready", session.step


def eeprom_dump(firmware: Firmware, scratch: Path) -> str:
    ports = firmware.ctx.ports
    return betaflight.dump(
        BINARY,
        firmware.ctx.workdir / "eeprom.bin",
        scratch,
        ports.betaflight_config_sim_base,
        ports.betaflight_config_tcp_base,
    )


def test_a_setting_saved_in_its_cli_is_kept_and_typed_in_again(tmp_path: Path) -> None:
    events = Recorder()
    made: list[Firmware] = []

    def factory(ctx: SpawnContext, ev: Events, physics: PhysicsProcess) -> Firmware:
        firmware = make_firmware(ctx, ev, physics)
        made.append(firmware)
        return firmware

    session = Session(load(), events, slot=SLOT, firmware_factory=factory)
    session.start()
    try:
        session.command("start", location="billy-bishop", vehicle=VEHICLE)
        wait_for("ready", lambda: session.state in ("ready", "failed"), 120)
        assert session.state == "ready", session.step
        firmware = made[-1]
        assert isinstance(firmware, Betaflight) and firmware.proc is not None
        assert RATE not in eeprom_dump(firmware, tmp_path / "dump")
        assert not events.of("tune")

        # Saved in the CLI: Betaflight reboots, and what it saved is told from the game's own.
        port = session.configurator_port()
        assert port is not None
        before = firmware.proc
        said = cli(port, RATE, "save")
        assert "roll_srate set to 55" in said, said
        wait_for("its reboot", lambda: firmware.proc is not before and firmware.alive(), 10)
        # Betaflight saves on its own too (a stick command's trim): nothing is kept of a save
        # until its configurator has been on the port, as the server's bridge says when it goes.
        time.sleep(1.5)
        assert not events.of("tune")
        session.configurator_closed()
        wait_for("its settings kept", lambda: bool(events.of("tune")), 10)
        kept = events.of("tune")[-1]
        assert kept["vehicle"] == VEHICLE and kept["video"] == "analog"
        # In its rate profile, which is selected again after.
        assert kept["lines"] == ["rateprofile 0", RATE, "rateprofile 0"]
        assert tune.kept(tune.load(VEHICLE), "digital") == kept["lines"]
        time.sleep(1)
        assert session.state == "ready"

        # Another video system: the eeprom is typed afresh, the game's OSD for it and the
        # player's rate after.
        since = len(events.of("status"))
        session.set_video("digital")
        respawned(session, events, since)
        now = eeprom_dump(made[-1], tmp_path / "dump")
        assert RATE in now and "set vcd_video_system = HD" in now
        assert tune.kept(tune.load(VEHICLE), "digital") == kept["lines"], "nothing new to keep"

        # A dump from a quad of the player's own: its tune goes in after what is kept (the
        # later rate wins), the rest of it nowhere, and what is kept is read back plain.
        since = len(events.of("status"))
        session.tune("import", VEHICLE, THEIR_DUMP)
        respawned(session, events, since)
        kept = events.of("tune")[-1]["lines"]
        assert kept == [
            "set gyro_lpf1_static_hz = 200",
            "profile 1",
            "set p_pitch = 61",
            "rateprofile 0",
            "set roll_srate = 77",
            "profile 0",
            "rateprofile 0",
        ]
        now = eeprom_dump(made[-1], tmp_path / "dump")
        assert "set roll_srate = 77" in now and "serial UART1 1 " in now  # its ports the game's
        assert tune.kept(tune.load(VEHICLE), "digital") == kept
        # What Betaflight would not take of it was said, and is not kept.
        assert any("no_such_setting" in m["text"] for m in events.of("log"))

        # The game's settings asked back: the vehicle starts again without the player's.
        since = len(events.of("status"))
        session.tune("reset", VEHICLE)
        respawned(session, events, since)
        assert events.of("tune")[-1]["lines"] == []
        assert tune.load(VEHICLE) == ""
        assert RATE not in eeprom_dump(made[-1], tmp_path / "dump")
    finally:
        session.close()
    assert tune.load(VEHICLE) == "", "stopping keeps nothing that was not saved"
