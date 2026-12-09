// The simulator's worker (DESIGN.md §18): the web version's session (session.ts) on a thread
// of its own, so the firmware and the physics never wait on the page's drawing. The page
// (net/worker-link.ts) posts `init` once, then the messages it would send the game's server;
// this posts back what the server would send, and each true pose as its 18 doubles
// (transferred, not copied).
//
// The quad runs on this thread's timer: every few milliseconds it is stepped up to now, a
// millisecond a frame. A worker's timers keep their rate when the tab is hidden, and a long
// stall (the machine asleep) is not caught up (session.ts's LATE_S).

import type { ContentMsg } from "../net/protocol.ts";
import { type Incoming, type Outgoing, type SimData, WebSession } from "./session.ts";

/** The page's first message: the content it loaded, where the simulator's files are, and the
 * player's own flight controller settings as the page kept them (net/api.ts). */
export interface Init {
  ch: "init";
  content: ContentMsg;
  /** URLs of data/sim.json, sim/sim.wasm (Betaflight's) and sim/inav.wasm (INAV's). */
  simData: string;
  module: string;
  inavModule: string;
  tunes: Record<string, string>;
}

/** The firmware's configurator, plugging into the quad's flight controller (DESIGN.md §6.6):
 * `port` carries that serial port's bytes both ways, straight between the configurator's frame
 * (configurator-socket.ts) and this worker, with "open" or "close" first from here (a flight
 * controller is up, or none is), "close" from here when the flight controller drops the link
 * (a reboot), and "close" from there as it unplugs. */
export interface Plugging {
  ch: "configurator";
  /** Null: the configurator's frame has gone (a frame taken off the page says nothing down
   * its port), so whatever is plugged in is unplugged. */
  port: MessagePort | null;
}

/** The player's own settings for a vehicle have changed: for the page to keep ("": none). */
export interface TuneKept {
  ch: "tune-kept";
  vehicle: string;
  text: string;
}

/** Open-Meteo's elevation API (Copernicus DEM, 90 m; no key, open to pages), as the game's
 * server asks it (drone_duels.world.elevation): the ground under a place the player typed in. */
const ELEVATION_URL = "https://api.open-meteo.com/v1/elevation";

async function groundAlt(lat: number, lon: number): Promise<number> {
  const url = `${ELEVATION_URL}?latitude=${lat.toFixed(6)}&longitude=${lon.toFixed(6)}`;
  let response: Response;
  try {
    response = await fetch(url, { signal: AbortSignal.timeout(10_000) });
  } catch (err) {
    throw new Error(`could not look it up (${String(err)})`);
  }
  if (!response.ok) throw new Error(`could not look it up (${response.status})`);
  const alt = ((await response.json()) as { elevation?: unknown[] }).elevation?.[0];
  if (typeof alt !== "number" || !Number.isFinite(alt)) throw new Error("no height in the answer");
  return alt;
}

/** Between runs of the quad, ms: a timer's least. */
const TICK_MS = 4;

interface Scope {
  postMessage(message: unknown, transfer?: Transferable[]): void;
  onmessage: ((e: MessageEvent<Init | Plugging | Incoming>) => void) | null;
}
const scope = self as unknown as Scope;
const now = (): number => performance.now() / 1000;

let session: WebSession | null = null;
const early: Incoming[] = [];

async function start(init: Init): Promise<void> {
  const data = (await (await fetch(init.simData)).json()) as SimData;
  let module: Promise<WebAssembly.Module> | null = null;
  let inavModule: Promise<WebAssembly.Module> | null = null;
  session = new WebSession({
    content: init.content,
    sim: data,
    module: () => {
      module ??= WebAssembly.compileStreaming(fetch(init.module)).catch((err: unknown) => {
        module = null; // offline, say: the next start asks again
        throw new Error(`could not load the simulator: ${String(err)}`);
      });
      return module;
    },
    inavModule: () => {
      inavModule ??= WebAssembly.compileStreaming(fetch(init.inavModule)).catch((err: unknown) => {
        inavModule = null;
        throw new Error(`could not load INAV: ${String(err)}`);
      });
      return inavModule;
    },
    send: (msg: Outgoing) => scope.postMessage(msg),
    tunes: init.tunes,
    keepTune: (vehicle, text) =>
      scope.postMessage({ ch: "tune-kept", vehicle, text } satisfies TuneKept),
    pose: (frame) => scope.postMessage(frame, [frame.buffer]),
    yield: () => new Promise((done) => setTimeout(done, 0)),
    groundAlt,
  });
  for (const msg of early.splice(0)) session.handle(msg, now());
  setInterval(() => session?.tick(now()), TICK_MS);
  scope.postMessage({ ch: "open" });
}

/** Unplug the configurator plugged in now, if one is. */
let unplugNow: (() => void) | null = null;

function plugIn(port: MessagePort): void {
  const drop = () => {
    port.postMessage("close");
    port.close();
  };
  const plug = session?.configurator((bytes) => port.postMessage(bytes), drop);
  if (!plug) {
    drop();
    return;
  }
  const unplug = () => {
    if (unplugNow === unplug) unplugNow = null;
    plug.close();
    port.close();
  };
  unplugNow = unplug;
  port.onmessage = (e: MessageEvent<Uint8Array | "close">) => {
    if (e.data === "close") unplug();
    else plug.write(e.data);
  };
  port.postMessage("open");
}

scope.onmessage = (e) => {
  const msg = e.data;
  if (msg.ch === "configurator") {
    if (msg.port) plugIn(msg.port);
    else unplugNow?.();
  } else if (msg.ch === "init") {
    start(msg).catch((err: unknown) => {
      scope.postMessage({
        ch: "log",
        level: "error",
        source: "server",
        text: `the simulator did not start: ${String(err)}`,
      });
    });
  } else if (session) {
    session.handle(msg, now());
    // The sticks reach the firmware now, not at the next timer.
    if (msg.ch === "rc") session.tick(now());
  } else {
    early.push(msg);
  }
};
