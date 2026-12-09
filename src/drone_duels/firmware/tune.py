"""The player's own settings for a flight controller, kept (DESIGN.md §6.6).

What a player changes in the firmware's configurator is saved by the firmware in its eeprom,
which the game types afresh whenever its own settings files, the video system or the firmware's
build change. So their changes are kept apart, as CLI commands: the firmware's `dump all` of the
eeprom as they saved it, less its dump of the eeprom as the game typed it (`changes`). They are
typed in again after the game's files, into any eeprom made later, so a newer game's settings
come through wherever the player set nothing of their own, and a command a newer firmware no
longer takes is skipped and said.

A dump is commands in sections: the master's, then each profile's after the command that selects
it (`profile 1`, `rateprofile 2`), and last the selections it was made with. A command is kept
when its section of the game's dump has no such line. `feature`, `beeper` and `beacon` are
switches, listed off (`feature -GPS`) and then on: they are compared by what they end up as.

The OSD's settings (`osd_*`, `vcd_*`) are laid out for one video system's grid, so they are kept
by video system; everything else is the vehicle's, whatever it is watched through. One file a
vehicle, beside the player's preferences (`path`).

A dump from a quad of the player's own can be taken in too (`tuning`, `add`), but only its
tune: each PID and rate profile's settings and the gyro's filters. A whole dump would undo what
the game needs of the firmware to fly it at all (its serial ports, its receiver, the switches
the game's modes are on; and a `diff all` begins by putting everything back to the firmware's
defaults), and names a board's pins the simulator has none of.

web/src/sim/tune.ts is this module in the page, for the web version; both are held to
web/test/fixtures/tune.json.
"""

import re
from dataclasses import dataclass, field
from pathlib import Path

from drone_duels.server import prefs

DUMP = "dump all"
"""The CLI command whose output `changes` compares."""
SWITCHES = ("feature", "beeper", "beacon")
NOT_SETTINGS = (
    "batch",
    "save",
    "defaults",
    "dump",
    "diff",
    "board_name",
    "manufacturer_id",
    "mcu_id",
    "signature",
)
"""Commands in a dump that set nothing of the player's."""
VIDEO_SETTINGS = ("set osd_", "set vcd_", "osd_layout ")
TUNING_PROFILES = ("profile", "rateprofile")
"""The kinds of profile whose settings are a tune: PIDs and their filters, and rates."""
TUNING_MASTER = (
    "set gyro_lpf",
    "set gyro_notch",
    "set dyn_notch_",
    "set simplified_gyro_filter",
    "set rc_smoothing",
    "set deadband",
    "set yaw_deadband",
)
"""The master settings that are a tune's: the gyro's filters, and the sticks' smoothing and
deadbands."""
VIDEO_HEADING = "# video: "
_CONTEXT = re.compile(
    r"(profile|rateprofile|battery_profile|control_profile|mixer_profile) \d+"
)


@dataclass
class Settings:
    """A dump, read: each section's commands (the master's under ""), what each switch ends up
    as, and each kind of profile's selection (the last command that selects one)."""

    lines: dict[str, list[str]] = field(default_factory=lambda: {"": []})
    switches: dict[str, bool] = field(default_factory=dict)
    selected: dict[str, str] = field(default_factory=dict)


def read(dump: str) -> Settings:
    out = Settings()
    context = ""
    for raw in dump.splitlines():
        line = " ".join(raw.split())
        if not line or line[0] in "#[":
            continue  # a comment, the prompt's echo, or SITL's own prints
        word = line.split(" ", 1)[0]
        if word in NOT_SETTINGS:
            continue
        if _CONTEXT.fullmatch(line):
            context = line
            out.selected[word] = line
            out.lines.setdefault(context, [])
        elif word in SWITCHES and " " in line:
            name = line.split(" ", 1)[1]
            out.switches[f"{word} {name.lstrip('-')}"] = not name.startswith("-")
        else:
            out.lines[context].append(line)
    return out


def changes(dump: str, baseline: str) -> list[str]:
    """The commands that make the settings of `baseline` (a dump) those of `dump`."""
    new, old = read(dump), read(baseline)
    out: list[str] = []
    for key, on in new.switches.items():
        if old.switches.get(key) != on:
            word, name = key.split(" ", 1)
            out.append(f"{word} {name}" if on else f"{word} -{name}")
    touched: set[str] = set()
    for context, lines in new.lines.items():
        had = set(old.lines.get(context, ()))
        fresh = [line for line in lines if line not in had]
        if not fresh:
            continue
        if context:
            out.append(context)
            touched.add(context.split(" ", 1)[0])
        out += fresh
    for kind, selection in new.selected.items():
        if kind in touched or old.selected.get(kind) != selection:
            out.append(selection)
    return out


def tuning(dump: str) -> list[str]:
    """The tune in a dump (or a diff) of the player's own: its commands, the rest left out.
    What it returns reads as itself."""
    settings = read(dump)
    out = [line for line in settings.lines[""] if line.startswith(TUNING_MASTER)]
    for context, lines in settings.lines.items():
        sets = [line for line in lines if line.startswith("set ")]
        if context.split(" ", 1)[0] in TUNING_PROFILES and sets:
            out += [context, *sets]
    out += [settings.selected[kind] for kind in TUNING_PROFILES if kind in settings.selected]
    return out


def is_video(line: str) -> bool:
    return line.startswith(VIDEO_SETTINGS)


# The player's file.


def path(vehicle: str) -> Path:
    """Where a vehicle's kept settings are: beside the player's preferences."""
    return prefs.path().parent / "tunes" / f"{vehicle}.cli"


def parse(text: str) -> dict[str, list[str]]:
    """A kept file's commands: the vehicle's under "", each video system's under its name."""
    out: dict[str, list[str]] = {"": []}
    part = ""
    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith(VIDEO_HEADING):
            part = line[len(VIDEO_HEADING) :].strip()
            out.setdefault(part, [])
        elif line and not line.startswith("#"):
            out[part].append(line)
    return out


def format(parts: dict[str, list[str]]) -> str:  # noqa: A001 - parse's other half
    """`parse`, the other way: "" when there is nothing to keep."""
    out = list(parts.get("", ()))
    for part, lines in parts.items():
        if part and lines:
            out += [VIDEO_HEADING + part, *lines]
    return "\n".join(out) + "\n" if out else ""


def kept(text: str, video: str) -> list[str]:
    """The commands to type in for a video system: the vehicle's, then that system's."""
    parts = parse(text)
    return parts[""] + parts.get(video, [])


def keep(text: str, video: str, changed: list[str]) -> str:
    """A kept file's text with `changed` (`changes`, made under `video`) in it: the vehicle's
    commands and that video system's are these now; another system's stay."""
    parts = parse(text)
    parts[""] = [line for line in changed if not is_video(line)]
    parts[video] = [line for line in changed if is_video(line)]
    return format(parts)


def add(text: str, lines: list[str]) -> str:
    """A kept file's text with `lines` (`tuning`) after the vehicle's own: typed in later, they
    win. The next eeprom made is read back and the text made plain again (firmware.betaflight)."""
    parts = parse(text)
    parts[""] = parts[""] + lines
    return format(parts)


def load(vehicle: str) -> str:
    try:
        return path(vehicle).read_text()
    except OSError:
        return ""


def save(vehicle: str, text: str) -> None:
    p = path(vehicle)
    if not text:
        p.unlink(missing_ok=True)
        return
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(".tmp")
    tmp.write_text(text)
    tmp.replace(p)
