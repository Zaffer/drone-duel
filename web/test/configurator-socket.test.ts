// The configurator's stand-in for a WebSocket in the web version (src/configurator-socket.ts):
// against a parent page that hands its port to a flight controller of the test's own.

import { afterAll, beforeAll, describe, expect, test } from "bun:test";

class Real {
  constructor(
    readonly url: string,
    readonly protocols?: string | string[],
  ) {}
}

/** The far ends of the ports the frame has asked its parent for. */
const asked: MessagePort[] = [];
const frame = {
  WebSocket: Real as unknown as typeof WebSocket,
  location: { origin: "https://game.example" },
  parent: {
    postMessage(message: { duels?: string }, origin: string, transfer: MessagePort[]) {
      if (message.duels === "configurator" && origin === "https://game.example") {
        asked.push(transfer[0]!);
      }
    },
  },
};
const tick = (ms = 5) => new Promise((done) => setTimeout(done, ms));

beforeAll(async () => {
  (globalThis as { window?: unknown }).window = frame;
  await import("../src/configurator-socket.ts");
});

afterAll(() => {
  delete (globalThis as { window?: unknown }).window;
});

/** A socket to the simulator, and the flight controller's end of its port. */
function connect(): { ws: WebSocket; port: MessagePort; events: string[]; got: Uint8Array[] } {
  const ws = new frame.WebSocket("ws://simulator.invalid/uart1", ["binary"]);
  const port = asked.pop()!;
  const events: string[] = [];
  const got: Uint8Array[] = [];
  port.onmessage = (e: MessageEvent<Uint8Array | "close">) =>
    e.data === "close" ? events.push("unplugged") : got.push(e.data);
  ws.onopen = () => events.push("open");
  ws.onclose = (e) => events.push(`close ${e.code}`);
  return { ws, port, events, got };
}

describe("the configurator's socket to the simulator", () => {
  test("any other address is a real WebSocket's", () => {
    const ws = new frame.WebSocket("ws://192.168.4.1:5761", ["binary"]);
    expect(ws).toBeInstanceOf(Real);
    expect(asked.length).toBe(0);
  });

  test("opens when the flight controller says so, and carries bytes both ways", async () => {
    const { ws, port, events, got } = connect();
    expect(ws.readyState).toBe(0);
    expect(ws.protocol).toBe("binary");
    port.postMessage("open");
    await tick();
    expect(events).toEqual(["open"]);
    expect(ws.readyState).toBe(1);

    ws.send(new Uint8Array([36, 88, 60]));
    ws.send(new Uint8Array([1, 2, 3, 4]).buffer);
    await tick();
    expect(got.map((b) => [...b])).toEqual([
      [36, 88, 60],
      [1, 2, 3, 4],
    ]);

    const heard: number[][] = [];
    ws.onmessage = async (e: MessageEvent<Blob>) => {
      heard.push([...new Uint8Array(await e.data.arrayBuffer())]);
    };
    port.postMessage(new Uint8Array([36, 88, 62, 7]));
    await tick();
    expect(heard).toEqual([[36, 88, 62, 7]]);

    ws.close();
    await tick();
    expect(events).toEqual(["open", "unplugged", "close 1000"]);
    expect(ws.readyState).toBe(3);
  });

  test("no flight controller up: refused, to try again", async () => {
    const { ws, port, events } = connect();
    port.postMessage("close");
    await tick();
    expect(events).toEqual(["close 1013"]);
    expect(ws.readyState).toBe(3);
  });

  test("a link the flight controller drops closes after its last words have been read", async () => {
    const { ws, port, events } = connect();
    port.postMessage("open");
    await tick();
    ws.onmessage = async (e: MessageEvent<Blob>) => {
      events.push(new TextDecoder().decode(await e.data.arrayBuffer()));
    };
    port.postMessage(new TextEncoder().encode("Rebooting"));
    port.postMessage("close");
    await tick(300);
    expect(events).toEqual(["open", "Rebooting", "close 1000"]);
  });
});
