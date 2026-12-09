"""The player's own flight controller settings, kept as commands (drone_duels.firmware.tune):
the cases the page's twin (web/src/sim/tune.ts) is held to as well."""

import json
from pathlib import Path
from typing import Any

import pytest

from drone_duels.firmware import tune

CASES: dict[str, Any] = json.loads(
    (Path(__file__).parents[1] / "web" / "test" / "fixtures" / "tune.json").read_text()
)


@pytest.mark.parametrize("case", CASES["changes"], ids=lambda c: c["name"])
def test_changes(case: dict[str, Any]) -> None:
    assert tune.changes(case["dump"], case["baseline"]) == case["changes"]


@pytest.mark.parametrize("case", CASES["kept"], ids=lambda c: c["name"])
def test_kept_by_video_system(case: dict[str, Any]) -> None:
    after = tune.keep(case["text"], case["video"], case["changed"])
    assert after == case["after"]
    for video, lines in case["lines"].items():
        assert tune.kept(after, video) == lines


@pytest.mark.parametrize("case", CASES["tuning"], ids=lambda c: c["name"])
def test_the_tune_in_a_dump_of_the_players_own(case: dict[str, Any]) -> None:
    assert tune.tuning(case["dump"]) == case["tuning"]


@pytest.mark.parametrize("case", CASES["added"], ids=lambda c: c["name"])
def test_added(case: dict[str, Any]) -> None:
    assert tune.add(case["text"], case["lines"]) == case["after"]


def test_the_file_is_beside_the_preferences(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("DRONE_DUELS_PREFS", str(tmp_path / "prefs.json"))
    assert tune.load("quad") == ""
    tune.save("quad", "set a = 1\n")
    assert (tmp_path / "tunes" / "quad.cli").read_text() == "set a = 1\n"
    assert tune.load("quad") == "set a = 1\n"
    tune.save("quad", "")
    assert not (tmp_path / "tunes" / "quad.cli").exists()
