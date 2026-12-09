"""The firmware's configurator in the page (drone_duels.server.configurator): its page as served,
and the bridge from its WebSocket to the firmware's configurator port, against a board that
only echoes."""

import socket
import threading
import time
from collections.abc import Iterator

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from drone_duels.server import configurator
from drone_duels.server.app import create_app

GREETING = b"\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n# "


class Board:
    """A flight controller's configurator port: what it is sent comes back after a `<`; a `#`
    opens its CLI, as Betaflight's does, and `exit` there drops the link, as its reboot does."""

    def __init__(self) -> None:
        self.server = socket.create_server(("127.0.0.1", 0))
        self.port: int = self.server.getsockname()[1]
        self.got = b""
        self.links = 0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            self.links += 1
            with conn:
                while data := conn.recv(4096):
                    self.got += data
                    if b"exit" in data:
                        break
                    conn.sendall(GREETING if data == b"#" else b"<" + data)

    def wait(self, what: bytes, timeout: float = 3.0) -> bool:
        deadline = time.monotonic() + timeout
        while what not in self.got and time.monotonic() < deadline:
            time.sleep(0.02)
        return what in self.got

    def close(self) -> None:
        self.server.close()


@pytest.fixture
def board() -> Iterator[Board]:
    b = Board()
    yield b
    b.close()


def app_with(board: Board | None) -> FastAPI:
    app = create_app()
    app.state.session.configurator_port = lambda: board.port if board else None
    return app


def test_the_page_is_marked_as_served_by_a_device() -> None:
    html = configurator.index_html("<!doctype html><html><head><title>x</title></head></html>")
    assert '<meta name="bf-transport" content="websocket">' in html
    assert html.index("bf-transport") < html.index("<title>")
    for setting in ("firstRun", "darkTheme", "analyticsOptOut", "autoConnect"):
        assert setting in html


def test_the_bridge_carries_bytes_both_ways(board: Board) -> None:
    with (
        TestClient(app_with(board)) as client,
        client.websocket_connect("/ws/configurator", subprotocols=["binary"]) as ws,
    ):
        assert ws.accepted_subprotocol == "binary"
        ws.send_bytes(b"$X<\x00\x01\x00\x00\x00")
        assert ws.receive_bytes() == b"<$X<\x00\x01\x00\x00\x00"
        ws.send_bytes(b"again")
        assert ws.receive_bytes() == b"<again"
    time.sleep(0.2)
    assert b"exit" not in board.got  # never in its CLI: left as it is


def test_no_firmware_no_link() -> None:
    with TestClient(app_with(None)) as client, pytest.raises(WebSocketDisconnect):
        with client.websocket_connect("/ws/configurator"):
            pass


def test_another_sites_page_cannot_reach_the_firmware(board: Board) -> None:
    with TestClient(app_with(board)) as client:
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect(
                "/ws/configurator", headers={"origin": "https://evil.example"}
            ):
                pass
    assert board.links == 0


def test_a_page_gone_with_the_cli_open_leaves_it(board: Board) -> None:
    with TestClient(app_with(board)) as client:
        with client.websocket_connect("/ws/configurator") as ws:
            ws.send_bytes(b"#")
            assert ws.receive_bytes() == GREETING
        assert board.wait(b"\rexit\r")


def test_the_cli_is_seen_across_reads() -> None:
    watch = configurator.CliWatch()
    watch.feed(b"$X>\x00\x01\x00\x00\x00\r\nEnteri")
    assert not watch.open
    watch.feed(b"ng CLI Mo")
    watch.feed(b"de, type 'exit'")
    assert watch.open
