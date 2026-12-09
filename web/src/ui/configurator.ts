// The flight controller's own configurator, in a frame over the game (DESIGN.md §6.6):
// Betaflight's, served beside the page, connecting by itself to the quad's firmware (its UART1,
// as to a board's USB port). Where it connects is the link's to say (net/server.ts): the
// server's bridge, a WebSocket; or, in the web version, the flight controller in the page's
// worker, which the frame's stand-in for a WebSocket asks this page for (`plug`).
//
// In flight the sim keeps running under it and the radio's sticks still reach the firmware
// (flight.ts), so its Receiver tab shows them; the keys go to the frame. From the main menu
// there is no flight: the vehicle is started on its pad for as long as the configurator is
// open (`bench`), fed the radio from here, and stopped as it closes. The frame is loaded once
// the vehicle is ready: it connects as it loads, and there is nothing to connect to before.

import { effect, signal } from "alien-signals";
import { toFirmware } from "../input/mapping.ts";
import { radio } from "../input/radio.ts";
import type { RcMsg, TuneData, Vehicle } from "../net/protocol.ts";
import { link } from "../net/server.ts";
import { asset, SIM_HOST } from "../net/target.ts";
import { tuning } from "../sim/tune.ts";
import { config, content, location, locationId, paused, vehicleId } from "../state/app.ts";
import { inputSource } from "../state/input.ts";
import { prefs } from "../state/prefs.ts";
import { sessionStarting, status } from "../state/session.ts";
import { isGpsPlace } from "../world/places.ts";
import { h } from "./h.ts";

type Firmware = Vehicle["firmware"]["kind"];

/** Each firmware as the game has it. */
export const FIRMWARE_NAMES: Record<Firmware, string> = {
  "ardupilot-copter": "ArduCopter 4.7",
  betaflight: "Betaflight 2026.6",
  inav: "INAV 9.1",
  none: "no FC",
};

const NAMES = { betaflight: "Betaflight Configurator", inav: "INAV Configurator" } as const;
export type ConfiguratorKind = keyof typeof NAMES;

/** The configurator the game has for a vehicle's flight controller, if any. */
export function configuratorFor(v: Vehicle | null): ConfiguratorKind | null {
  const kind = v?.firmware.kind;
  if (!kind || !(kind in NAMES) || !config()?.configurators.includes(kind)) return null;
  return kind as ConfiguratorKind;
}

export const configuratorName = (kind: ConfiguratorKind): string => NAMES[kind];

/** The frame's page: the configurator, told where to connect as it loads. */
export function configuratorPage(kind: ConfiguratorKind, address: string): string {
  const url = new URL(asset(`configurator/${kind}/index.html`));
  // INAV's (the web version's only) connects as to SITL, over TCP to UART1's port; its frame's
  // stand-in for Electron (inav-configurator-shim.ts) takes the simulator's host as the page's.
  url.searchParams.set("connect", kind === "inav" ? `tcp://${SIM_HOST}:5761` : address);
  return url.href;
}

/** What is kept of the player's own settings for a vehicle (protocol.TuneData), as last
 * said: asked for with `askTune`, and said again whenever the configurator's saves are kept. */
export const tune = signal<TuneData | null>(null);
let wired = false;

export function askTune(vehicle: string): void {
  if (!wired) {
    wired = true;
    link.on("tune").subscribe((t) => tune(t));
  }
  link.send({ ch: "tune", action: "get", vehicle, text: "" });
}

/** Forget them: the vehicle, if it is up, starts again on the game's settings. */
export function resetTune(vehicle: string): void {
  link.send({ ch: "tune", action: "reset", vehicle, text: "" });
}

/** The tune in a dump or diff from a quad of the player's own, as its commands (the rest of
 * the dump left out: sim/tune.ts, as the session does it again). */
export const tuneIn = (dump: string): string[] => tuning(dump);

/** Add those to what is kept: the vehicle, if it is up, starts again with them. */
export function importTune(vehicle: string, lines: readonly string[]): void {
  link.send({ ch: "tune", action: "import", vehicle, text: lines.join("\n") });
}

export interface Opening {
  /** From the main menu: the vehicle to start on its pad for the configurator, and stop
   * after. Not given in flight: the vehicle flown is the one. */
  bench?: string;
  /** After it has closed. */
  closed?: () => void;
}

export function openConfigurator(
  root: HTMLElement,
  kind: ConfiguratorKind,
  { bench, closed }: Opening = {},
): void {
  if (root.querySelector(".configurator")) return;
  paused(true);
  const abort = new AbortController();
  const frame = h("iframe", { title: NAMES[kind] });
  frame.addEventListener("load", () => frame.focus());
  const waiting = h("p", { class: "configurator-wait muted" });

  if (bench) {
    const place = locationId() ?? Object.keys(content()?.locations ?? {})[0] ?? "";
    // A GPS point typed in the menu is not in the content: it goes with the start.
    const gps = location();
    const typed = gps && isGpsPlace(gps.id) && gps.id === place ? gps : null;
    const firmware = content()?.vehicles[bench]?.firmware.kind ?? "none";
    vehicleId(bench);
    link.send({ ch: "video", system: prefs().video.system });
    link.send({
      ch: "session",
      action: "start",
      location: place,
      vehicle: bench,
      pad: 0,
      place: typed,
      payload: null,
    });
    sessionStarting(place, bench, 0);
    // The radio, as a flight would send it (the server's own radio it reads itself): the
    // configurator's Receiver and Modes tabs show the sticks and switches moving.
    let seq = 0;
    radio.samples().subscribe(
      (ch) => {
        if (inputSource() === "server" || status().state !== "ready") return;
        link.send({ ch: "rc", seq: ++seq, us: toFirmware(ch, firmware) as RcMsg["us"] });
      },
      { signal: abort.signal },
    );
  }

  // The web version: the frame's stand-in for a WebSocket asks for the flight controller.
  window.addEventListener(
    "message",
    (e: MessageEvent<{ duels?: string } | null>) => {
      const port = e.ports[0];
      if (e.source !== frame.contentWindow || e.origin !== window.location.origin) return;
      if (e.data?.duels === "configurator" && port) link.plug(port);
    },
    { signal: abort.signal },
  );

  let loaded = false;
  const stop = effect(() => {
    const s = status();
    if (loaded) return;
    if (s.state === "ready") {
      loaded = true;
      waiting.remove();
      frame.src = configuratorPage(kind, link.configurator);
    } else {
      waiting.textContent =
        s.state === "failed"
          ? `The flight controller did not start: ${s.step}`
          : `Starting the flight controller… ${s.step}`;
    }
  });
  const close = () => {
    stop();
    abort.abort();
    overlay.remove();
    link.unplug();
    if (bench) {
      link.send({
        ch: "session",
        action: "stop",
        location: null,
        vehicle: null,
        pad: 0,
        place: null,
        payload: null,
      });
    }
    paused(false);
    closed?.();
  };
  // Esc with the keys outside the frame (in it, Esc is the configurator's own).
  window.addEventListener(
    "keydown",
    (e: KeyboardEvent) => {
      if (e.key === "Escape") {
        e.stopImmediatePropagation();
        close();
      }
    },
    { capture: true, signal: abort.signal },
  );
  const overlay = h(
    "div",
    { class: "configurator" },
    h(
      "div",
      { class: "configurator-bar" },
      h("strong", null, NAMES[kind]),
      h(
        "span",
        { class: "muted" },
        "The flight controller's own settings. It saves them only while disarmed; what it saves is kept.",
      ),
      h("button", { class: "primary", onclick: close }, bench ? "Done" : "Back to the game"),
    ),
    frame,
    waiting,
  );
  root.append(overlay);
}
