"""For every test: the player's own files (preferences, kept flight controller settings) are a
scratch directory's, never this machine's."""

from pathlib import Path

import pytest


@pytest.fixture(autouse=True)
def _scratch_prefs(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:  # pyright: ignore[reportUnusedFunction]
    monkeypatch.setenv("DRONE_DUELS_PREFS", str(tmp_path / "player" / "prefs.json"))
