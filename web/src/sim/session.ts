// The session, in the page (DESIGN.md §18): what drone_duels.session does on the game's
// server, for the web version, which has no server. It takes the page's messages
// (net/protocol.ts: session, rc, ground, wind, video...) and answers as the server would
// (status, telemetry, osd, physics, log, and the true pose), so the page above it is the same
// page.
//
// One vehicle at a time, at a location's start pad: Betaflight's quad (vehicle.ts) or INAV's
// wing (inav-wing.ts, started by `spawnInav`), stepped a millisecond at a time to keep up with
// the clock it is given (`tick`); or the truck, which has
// no firmware and whose physics is the page's own, so it is only ever "ready".
//
// Starting a quad: the module is fetched and compiled once; Betaflight's settings are typed
// into a fresh eeprom (once per video system, then kept); it boots on that, and its first
// seconds (the gyro's calibration, the boot's arming grace) are run through at once, not
// waited for. It is ready when it could arm on two looks half a second of its time apart, as
// the server waits.
//
// Betaflight's configurator (DESIGN.md §6.6) plugs into the quad's UART1 (`configurator`), as
// the server bridges it to its SITL's. A reboot asked there (Save and Reboot, the CLI's `save`
// and `exit`) ends the module's instance: the quad goes on with a new one, booted on the
// eeprom as it was left, the session still ready. What the player saved there is kept as the
// server keeps it (tune.ts): told from the game's settings by the firmware's own dump, given
// to the host to store, and typed in after the game's whenever an eeprom is made.
//
// Nothing here touches the page or a worker's globals: worker.ts gives it the content, the
// module and a way out, and web/test/sim-session.test.ts flies it under bun.

import type {
  ContentMsg,
  Location,
  LogMsg,
  OsdMsg,
  PhysicsMsg,
  StatusMsg,
  TelemetryMsg,
  TuneData,
} from "../net/protocol.ts";
import { configureInav, dumpInav, Inav } from "./inav.ts";
import { InavWing } from "./inav-wing.ts";
import { type Configured, configure, dump, FirmwareExit, Sim } from "./module.ts";
import type { Airframe } from "./quad.ts";
import { add, changes, keep, kept, tuning } from "./tune.ts";
import { BetaflightQuad, type Craft, FRAME_S } from "./vehicle.ts";
import type { Wind } from "./weather.ts";
import { wingModel } from "./wing-model.ts";

/** drone_duels.webdata.sim_data: per vehicle, what its simulator needs. */
export interface SimData {
  vehicles: Record<string, { airframe: string; settings: Record<"analog" | "digital", string> }>;
  airframes: Record<string, Airframe>;
}

/** The page's messages this session acts on (the rest of protocol.ts's it takes and drops). */
export type Incoming =
  | {
      ch: "session";
      action: "start" | "switch" | "reset" | "destroy" | "throw" | "stop";
      location?: string | null;
      vehicle?: string | null;
      pad?: number;
      /** A place not in the content: a GPS point typed in the menu. */
      place?: Location | null;
    }
  | { ch: "rc"; us: number[] }
  | { ch: "ground"; alt: number }
  | { ch: "wind"; wind: Wind; gust_now?: boolean }
  | { ch: "video"; system: "analog" | "digital" }
  | { ch: "target" }
  | { ch: "tune"; action: "get" | "reset" | "import"; vehicle: string; text?: string }
  | { ch: "dynamics" | "radio_source" | "hit" };

export type Outgoing = StatusMsg | TelemetryMsg | OsdMsg | PhysicsMsg | LogMsg | TuneData;

/** A configurator plugged into the flight controller's port (`WebSession.configurator`). */
export interface Plug {
  /** Bytes from the configurator. */
  write(bytes: Uint8Array): void;
  /** Unplugged. A flight controller left in its CLI is told to leave it (it reboots), as the
   * server's bridge does (drone_duels.server.configurator). */
  close(): void;
}

const CLI_ENTERED = "Entering CLI Mode";
const CLI_EXIT = new TextEncoder().encode("\rexit\r");

/** Whether the firmware is in its CLI, from the bytes it sends: in from its greeting, until
 * it reboots (and the link with it). */
export class CliWatch {
  open = false;
  private tail = "";

  feed(data: Uint8Array): void {
    const seen = this.tail + String.fromCharCode(...data.subarray(0, 4096));
    if (seen.includes(CLI_ENTERED)) this.open = true;
    this.tail = seen.slice(-(CLI_ENTERED.length - 1));
  }
}

const same = (a: Uint8Array, b: Uint8Array): boolean =>
  a.length === b.length && a.every((v, i) => v === b[i]);

/** An eeprom is its settings': the game's, then the player's own commands. */
const eepromKey = (settings: string, lines: readonly string[]): string =>
  `${settings}\n# kept\n${lines.join("\n")}`;

export interface Host {
  content: ContentMsg;
  sim: SimData;
  /** The simulator's module, compiled: asked for once, when the first quad starts. */
  module(): Promise<WebAssembly.Module>;
  /** INAV's module, compiled: asked for once, when the first wing starts. */
  inavModule(): Promise<WebAssembly.Module>;
  send(msg: Outgoing): void;
  /** The true pose: protocol.POSE_FIELDS, 18 doubles. The array is the caller's to keep. */
  pose(frame: Float64Array): void;
  /** The player's own flight controller settings as kept before, by vehicle (tune.ts's
   * text), and where a vehicle's go when they change ("": none are left). */
  tunes?: Record<string, string>;
  keepTune?(vehicle: string, text: string): void;
  /** Wait a turn of the event loop (so a long start can be overtaken). */
  yield(): Promise<void>;
  /** The ground's height above sea level at a point, looked up (a place whose ground is
   * "auto": one the player typed in; the content's are numbers in the web version's data). */
  groundAlt(lat: number, lon: number): Promise<number>;
}

/** No sticks for this long, s: the radio link is lost. */
const RC_TIMEOUT_S = 0.2;
const POSE_HZ = 120;
/** Behind the clock by more than this, s (the tab hidden, a pause): carry on from now. */
const LATE_S = 0.1;
/** Starting: Betaflight's first seconds are run this many frames at a time between turns of
 * the event loop, for at most READY_S of its time. */
const WARM_FRAMES = 250;
const READY_S = 30;
/** Ready when it could arm on two looks this far apart, frames. */
const READY_LOOK_FRAMES = 500;

export class WebSession {
  private state: StatusMsg["state"] = "idle";
  private step = "";
  private location: string | null = null;
  /** Where it started: the content's location, or the player's own. */
  private place: Location | null = null;
  /** Ground heights looked up, by "lat,lon": a respawn asks once. */
  private readonly grounds = new Map<string, number>();
  private vehicle: string | null = null;
  private pad = 0;
  private video: "analog" | "digital" = "analog";
  private wind: Wind | null = null;
  private origin: [number, number, number] | null = null;
  private headingDeg = 0;
  /** What flies: Betaflight's quad or INAV's wing. */
  private craft: Craft | null = null;
  private readonly eeproms = new Map<string, Configured>();
  private compiled: WebAssembly.Module | null = null;
  /** INAV's module (its eeproms are in `eeproms` too, by its own settings). */
  private inavCompiled: WebAssembly.Module | null = null;
  private readonly tunes: Map<string, string>;
  /** What the quad that is up was configured with, and its eeprom as last looked at: the
   * player's own settings are told by these. `plugged`: its configurator has been plugged in
   * (Betaflight saves on its own too, a stick command's accelerometer trim, say: a flight that
   * never opened the configurator leaves nothing kept). `off`: they are being put back to the
   * game's. */
  private tuned: {
    settings: string;
    video: "analog" | "digital";
    baseline: string;
    seen: Uint8Array;
    lines: string[];
    plugged: boolean;
    off: boolean;
  } | null = null;
  /** The configurator plugged in, if one is. */
  private plug: { out: (bytes: Uint8Array) => void; cli: CliWatch; gone: () => void } | null = null;
  /** Counts spawns: one overtaken by a later command stops at its next look. */
  private generation = 0;
  /** The clock (s) at which the quad's next frame is due, and its next pose. */
  private due = 0;
  private poseDue = 0;
  private lastRc = Number.NEGATIVE_INFINITY;
  private phase = "";

  constructor(private readonly host: Host) {
    this.tunes = new Map(Object.entries(host.tunes ?? {}));
  }

  /** A message from the page, at clock time `now`, s. */
  handle(msg: Incoming, now: number): void {
    switch (msg.ch) {
      case "session":
        this.command(msg, now);
        break;
      case "rc":
        this.lastRc = now;
        if (this.state === "ready") this.craft?.rc(msg.us);
        break;
      case "ground":
        this.craft?.setGround(msg.alt);
        break;
      case "wind":
        this.wind = msg.wind;
        this.craft?.setWind(msg.wind, msg.gust_now ?? false);
        break;
      case "video":
        this.setVideo(msg.system, now);
        break;
      case "target":
        this.log("warn", "the web version's quad does not fly itself");
        break;
      case "tune":
        this.tune(msg.action, msg.vehicle, msg.text ?? "", now);
        break;
      default:
        break; // dynamics, the server's radio, hits: not in the web version
    }
  }

  /** How the firmware of what flies dumps an eeprom image of its (tune.ts reads dumps). */
  private dumper(craft: Craft | null): ((image: Uint8Array) => string) | null {
    if (craft instanceof InavWing) {
      const module = this.inavCompiled;
      return module ? (image) => dumpInav(module, image) : null;
    }
    const module = this.compiled;
    return craft && module ? (image) => dump(module, image) : null;
  }

  /** Betaflight's quad, when that is what flies. */
  private get quad(): BetaflightQuad | null {
    return this.craft instanceof BetaflightQuad ? this.craft : null;
  }

  /** Run what flies up to clock time `now`, s. */
  tick(now: number): void {
    const craft = this.craft;
    if (!craft || this.state !== "ready") return;
    if (now - this.lastRc > RC_TIMEOUT_S) craft.rcLost();
    if (!Number.isFinite(this.due)) {
      this.due = this.poseDue = now;
    } else if (now - this.due > LATE_S) {
      this.poseDue += now - this.due;
      this.due = now;
    }
    try {
      while (this.due <= now) {
        craft.frame();
        this.due += FRAME_S;
        if (this.due >= this.poseDue) {
          this.poseDue += 1 / POSE_HZ;
          const frame = new Float64Array(18);
          if (craft.pose(frame)) this.host.pose(frame);
        }
      }
    } catch (err) {
      if (err instanceof FirmwareExit && err.code === 0 && this.reboot(craft)) return;
      const name = craft instanceof InavWing ? "INAV" : "Betaflight";
      this.fail(err instanceof FirmwareExit ? `${name} stopped (${err.code})` : String(err));
      return;
    }
    if (craft.phase !== this.phase) this.physics(craft.phase);
  }

  /** Plug a configurator into the quad's flight controller: `out` takes what the port sends,
   * and `gone` is called if the flight controller drops the link (it reboots: a board's USB
   * port goes with it, and its configurator plugs in again). Null when no flight controller
   * is up. One at a time: another takes the port over. */
  configurator(out: (bytes: Uint8Array) => void, gone: () => void = () => {}): Plug | null {
    if (!this.craft || this.state !== "ready") return null;
    if (this.tuned) this.tuned.plugged = true;
    this.plug?.gone();
    const cli = new CliWatch();
    const plug = {
      cli,
      gone,
      out: (bytes: Uint8Array) => {
        cli.feed(bytes);
        out(bytes);
      },
    };
    this.plug = plug;
    this.craft.configurator = plug.out;
    return {
      write: (bytes) => {
        if (this.plug === plug && this.state === "ready") this.craft?.toConfigurator(bytes);
      },
      close: () => {
        if (this.plug !== plug) return;
        this.plug = null;
        const craft = this.craft;
        if (!craft) return;
        craft.configurator = null;
        // Left in its CLI it would answer no MSP and never arm: leaving it reboots it, and
        // the reboot keeps what was saved.
        if (cli.open) craft.toConfigurator(CLI_EXIT);
        else this.keepTune();
      },
    };
  }

  /** The firmware asked for a reboot: what flies on a new instance of its flight controller,
   * booted on the eeprom as the old one left it. False if it could not be. */
  private reboot(craft: Craft): boolean {
    const inav = craft instanceof InavWing;
    const name = inav ? "INAV" : "Betaflight";
    const module = inav ? this.inavCompiled : this.compiled;
    if (!module) return false;
    this.keepTune();
    try {
      craft.hearConfigurator();
      if (craft instanceof InavWing) {
        const fc = new Inav(module, (line) => this.firmwareSays(line, "inav"));
        fc.boot(craft.eeprom());
        craft.reboot(fc);
      } else if (craft instanceof BetaflightQuad) {
        const sim = new Sim(module, (line) => this.firmwareSays(line));
        sim.boot(craft.eeprom());
        craft.reboot(sim);
      }
    } catch (err) {
      this.log("error", `${name} did not start again: ${String(err)}`);
      return false;
    }
    const plug = this.plug;
    this.plug = null;
    craft.configurator = null;
    plug?.gone();
    this.log("info", `${name} is rebooting`);
    return true;
  }

  /** If the eeprom has been written since it was last looked at, keep what of it is the
   * player's own, and say so. */
  private keepTune(): void {
    const { craft, tuned, vehicle } = this;
    const dumper = this.dumper(craft);
    if (!craft || !tuned || !tuned.plugged || tuned.off || !dumper || !vehicle) return;
    const name = craft instanceof InavWing ? "INAV" : "Betaflight";
    let image: Uint8Array;
    let now: string;
    try {
      image = craft.eeprom();
      if (same(image, tuned.seen)) return;
      now = dumper(image);
    } catch (err) {
      this.log("warn", `${name}'s settings could not be read back: ${String(err)}`);
      return;
    }
    tuned.seen = image;
    const text = keep(this.tunes.get(vehicle) ?? "", tuned.video, changes(now, tuned.baseline));
    if (text) this.tunes.set(vehicle, text);
    else this.tunes.delete(vehicle);
    this.host.keepTune?.(vehicle, text);
    const lines = kept(text, tuned.video);
    // That eeprom holds exactly these: the next start need not type them in again.
    this.eeproms.set(eepromKey(tuned.settings, lines), {
      eeprom: image,
      baseline: tuned.baseline,
      refused: "",
    });
    if (lines.join("\n") === tuned.lines.join("\n")) return;
    tuned.lines = lines;
    this.log("info", `kept ${lines.length} of your own ${name} settings`);
    this.host.send({ ch: "tune", vehicle, video: tuned.video, lines });
  }

  /** An eeprom just made with the player's commands in it, read back: what is kept is what
   * the firmware holds, so a tune taken from a dump of theirs loses what was the game's
   * anyway, what an earlier command set otherwise, and what the firmware rejected. The
   * commands kept now. */
  private readBack(
    vehicle: string,
    video: "analog" | "digital",
    settings: string,
    made: Configured,
    typed: string[],
    inav = false,
  ): string[] {
    const name = inav ? "INAV" : "Betaflight";
    const module = inav ? this.inavCompiled : this.compiled;
    if (!module) return typed;
    let held: string[];
    try {
      const now = inav ? dumpInav(module, made.eeprom) : dump(module, made.eeprom);
      held = changes(now, made.baseline);
    } catch (err) {
      this.log("warn", `${name}'s settings could not be read back: ${String(err)}`);
      return typed;
    }
    const text = keep(this.tunes.get(vehicle) ?? "", video, held);
    const lines = kept(text, video);
    if (lines.join("\n") === typed.join("\n")) return typed;
    if (text) this.tunes.set(vehicle, text);
    else this.tunes.delete(vehicle);
    this.host.keepTune?.(vehicle, text);
    this.eeproms.set(eepromKey(settings, lines), made);
    this.host.send({ ch: "tune", vehicle, video, lines });
    return lines;
  }

  /** protocol.TuneMsg: say what is kept for a vehicle; "reset" forgets it first, "import"
   * adds the tune in `text` (a dump of the player's own: tune.ts's `tuning`), and the vehicle,
   * if it is up, starts again on what is kept then. */
  private tune(
    action: "get" | "reset" | "import",
    vehicle: string,
    text: string,
    now: number,
  ): void {
    const mine = this.vehicle === vehicle;
    let changed = false;
    if (action === "reset") {
      if (mine && this.tuned) this.tuned.off = true;
      this.tunes.delete(vehicle);
      this.host.keepTune?.(vehicle, "");
      changed = true;
    } else if (action === "import") {
      const lines = tuning(text);
      if (lines.length > 0) {
        // What this run has saved so far, first; then no more from it.
        if (mine) this.keepTune();
        if (mine && this.tuned) this.tuned.off = true;
        const all = add(this.tunes.get(vehicle) ?? "", lines);
        this.tunes.set(vehicle, all);
        this.host.keepTune?.(vehicle, all);
        changed = true;
      }
      this.log(
        "info",
        lines.length > 0
          ? `import: took ${lines.length} commands of the dump's tune`
          : "import: no tune in it",
      );
    }
    if (changed && mine && ["starting", "ready", "failed"].includes(this.state)) {
      void this.spawn(vehicle, now);
    }
    this.host.send({
      ch: "tune",
      vehicle,
      video: this.video,
      lines: kept(this.tunes.get(vehicle) ?? "", this.video),
    });
  }

  private command(msg: Extract<Incoming, { ch: "session" }>, now: number): void {
    switch (msg.action) {
      case "start": {
        const location = msg.place ?? this.host.content.locations[msg.location ?? ""];
        if (!location) {
          this.fail(`no location ${msg.location}`);
          return;
        }
        this.location = location.id;
        this.place = location;
        this.pad = msg.pad ?? 0;
        this.wind = location.wind;
        void this.spawn(msg.vehicle ?? "", now);
        break;
      }
      case "switch":
        if (this.location === null) {
          this.fail("switch: nothing started");
          return;
        }
        void this.spawn(msg.vehicle ?? this.vehicle ?? "", now);
        break;
      case "reset":
        if (this.state === "ready" && this.craft) {
          this.craft.reset();
          // Still ready, but said again: a page waiting on the reset hears that it is done.
          this.status();
        } else if (this.vehicle !== null) {
          void this.spawn(this.vehicle, now);
        }
        break;
      case "destroy":
        this.teardown();
        this.state = "destroyed";
        this.step = "destroyed";
        this.status();
        break;
      case "stop":
        this.teardown();
        this.state = "idle";
        this.step = "";
        this.location = this.vehicle = this.origin = null;
        this.place = null;
        this.status();
        break;
      case "throw":
        if (this.state === "ready") this.craft?.launch();
        break;
      default:
        break;
    }
  }

  /** The OSD's grid follows the video system, and Betaflight takes it at boot: the vehicle
   * respawns at its start. */
  private setVideo(system: "analog" | "digital", now: number): void {
    if (system === this.video) return;
    this.video = system;
    if (this.vehicle && ["ready", "destroyed", "failed"].includes(this.state)) {
      void this.spawn(this.vehicle, now);
    } else {
      this.status();
    }
  }

  private async spawn(vehicleId: string, _now: number): Promise<void> {
    this.teardown();
    const mine = ++this.generation;
    const { content, sim } = this.host;
    const vehicle = content.vehicles[vehicleId];
    const location = this.place;
    if (!vehicle || !location) return this.fail(`no vehicle ${vehicleId}`);
    const pad = location.pads[Math.min(this.pad, location.pads.length - 1)]!;
    let ground = location.ground_alt_m;
    if (typeof ground !== "number") {
      const [lat, lon] = location.origin;
      const key = `${lat.toFixed(6)},${lon.toFixed(6)}`;
      const known = this.grounds.get(key);
      if (known === undefined) {
        this.state = "starting";
        this.setStep("finding the ground");
        try {
          ground = await this.host.groundAlt(lat, lon);
        } catch (err) {
          if (mine === this.generation) {
            this.fail(
              `ground height of ${location.name}: ${err instanceof Error ? err.message : String(err)}`,
            );
          }
          return;
        }
        if (mine !== this.generation) return;
        this.grounds.set(key, ground);
      } else {
        ground = known;
      }
    }
    this.vehicle = vehicle.id;
    this.origin = [pad.at[0], pad.at[1], ground];
    this.headingDeg = pad.heading_deg;
    this.state = "starting";
    if (vehicle.firmware.kind === "none") {
      // The truck: its physics is the page's own.
      this.state = "ready";
      this.step = "";
      this.status();
      this.log("info", `${vehicle.name} ready`);
      return;
    }
    const data = sim.vehicles[vehicle.id];
    if (vehicle.firmware.kind === "inav" && data) {
      return this.spawnInav(vehicle.name, vehicle.id, data, mine);
    }
    const airframe = data ? sim.airframes[data.airframe] : undefined;
    if (vehicle.firmware.kind !== "betaflight" || !data || !airframe) {
      return this.fail(`${vehicle.name} does not fly in the web version`);
    }
    let ready: BetaflightQuad;
    let own: string[] = [];
    try {
      this.setStep("loading the simulator");
      const module = await this.host.module();
      if (mine !== this.generation) return;
      this.compiled = module;
      const video = this.video;
      const settings = data.settings[video];
      let lines = kept(this.tunes.get(vehicle.id) ?? "", video);
      own = lines;
      let made = this.eeproms.get(eepromKey(settings, lines));
      if (!made) {
        this.setStep("typing Betaflight's settings in");
        await this.host.yield();
        if (mine !== this.generation) return;
        made = configure(module, settings, lines, (line) => this.firmwareSays(line));
        this.eeproms.set(eepromKey(settings, lines), made);
        if (made.refused) {
          this.log("warn", `Betaflight did not take all of your own settings (${made.refused})`);
        }
        if (lines.length > 0) lines = own = this.readBack(vehicle.id, video, settings, made, lines);
      }
      const tuned = { settings, video, baseline: made.baseline, seen: made.eeprom, lines };
      this.setStep("starting Betaflight");
      const instance = new Sim(module, (line) => this.firmwareSays(line));
      instance.boot(made.eeprom);
      const quad: BetaflightQuad = new BetaflightQuad(
        instance,
        airframe,
        this.origin,
        this.headingDeg,
        this.wind ?? location.wind,
        video,
        {
          telemetry: (m) => this.state === "ready" && this.quad === quad && this.host.send(m),
          osd: (m) => this.quad === quad && this.host.send(m),
        },
      );
      // Its first seconds, at once: ready when it could arm on two looks in a row.
      let clear = 0;
      let said = "";
      while (clear < 2) {
        for (let i = 0; i < WARM_FRAMES; i++) quad.frame();
        if (quad.frames % READY_LOOK_FRAMES === 0) {
          const blocked = quad.blocked;
          const ready = !quad.armed && blocked.length === 0;
          clear = ready ? clear + 1 : 0;
          const what = `Betaflight: ${blocked.join(", ") || "armed"}`;
          if (!ready && what !== said) {
            said = what;
            this.setStep(what);
          }
        }
        if (quad.frames * FRAME_S > READY_S) {
          throw new Error(`Betaflight is not ready to arm in ${READY_S} s: ${said}`);
        }
        await this.host.yield();
        if (mine !== this.generation) return;
      }
      // The poses' clock starts here, with the clock the page keeps.
      quad.startClock();
      this.craft = ready = quad;
      this.tuned = { ...tuned, plugged: false, off: false };
      this.due = this.poseDue = Number.NEGATIVE_INFINITY;
      this.lastRc = Number.NEGATIVE_INFINITY;
    } catch (err) {
      if (mine !== this.generation) return;
      const why = err instanceof Error ? err.message : String(err);
      this.fail(
        own.length > 0
          ? `${why}. Your own Betaflight settings are in it: Options, Firmware puts the game's back`
          : why,
      );
      return;
    }
    this.state = "ready";
    this.step = "";
    this.status();
    this.physics(ready.phase);
    this.log("info", `${vehicle.name} ready`);
  }

  /** INAV's wing: its settings typed into a fresh INAV (the game's, then the player's own),
   * once per video system and kept, booted on that, its first seconds run through at once,
   * ready when it could arm (all but the arm switch) on two looks in a row, as the server waits
   * for INAV SITL. What the player saves in its configurator is kept as Betaflight's is. */
  private async spawnInav(
    name: string,
    vehicleId: string,
    data: SimData["vehicles"][string],
    mine: number,
  ): Promise<void> {
    const origin = this.origin!;
    const location = this.place!;
    const says = (line: string) => this.firmwareSays(line, "inav");
    let ready: InavWing;
    let own: string[] = [];
    try {
      this.setStep("loading INAV");
      const module = await this.host.inavModule();
      if (mine !== this.generation) return;
      this.inavCompiled = module;
      const video = this.video;
      const settings = data.settings[video];
      let lines = kept(this.tunes.get(vehicleId) ?? "", video);
      own = lines;
      let made = this.eeproms.get(eepromKey(settings, lines));
      if (!made) {
        this.setStep("typing INAV's settings in");
        await this.host.yield();
        if (mine !== this.generation) return;
        made = configureInav(module, settings, lines, says);
        this.eeproms.set(eepromKey(settings, lines), made);
        if (made.refused) {
          this.log("warn", `INAV did not take all of your own settings (${made.refused})`);
        }
        if (lines.length > 0) {
          lines = own = this.readBack(vehicleId, video, settings, made, lines, true);
        }
      }
      const tuned = { settings, video, baseline: made.baseline, seen: made.eeprom, lines };
      this.setStep("starting INAV");
      const fc = new Inav(module, says);
      fc.boot(made.eeprom);
      const model = wingModel(data.airframe, origin, this.headingDeg, this.wind ?? location.wind);
      const wing: InavWing = new InavWing(fc, model, video, {
        telemetry: (m) => this.state === "ready" && this.craft === wing && this.host.send(m),
        osd: (m) => this.craft === wing && this.host.send(m),
      });
      let clear = 0;
      let said = "";
      while (clear < 2) {
        for (let i = 0; i < WARM_FRAMES; i++) wing.frame();
        if (wing.frames % READY_LOOK_FRAMES === 0) {
          const blocked = wing.blocked;
          const ready = !wing.armed && blocked.length === 0;
          clear = ready ? clear + 1 : 0;
          const what = `INAV: ${blocked.join(", ") || "armed"}`;
          if (!ready && what !== said) {
            said = what;
            this.setStep(what);
          }
        }
        if (wing.frames * FRAME_S > READY_S) {
          throw new Error(`INAV is not ready to arm in ${READY_S} s: ${said}`);
        }
        await this.host.yield();
        if (mine !== this.generation) return;
      }
      wing.startClock();
      this.craft = ready = wing;
      this.tuned = { ...tuned, plugged: false, off: false };
      this.due = this.poseDue = Number.NEGATIVE_INFINITY;
      this.lastRc = Number.NEGATIVE_INFINITY;
    } catch (err) {
      if (mine !== this.generation) return;
      const why = err instanceof Error ? err.message : String(err);
      this.fail(
        own.length > 0
          ? `${why}. Your own INAV settings are in it: Options, Firmware puts the game's back`
          : why,
      );
      return;
    }
    this.state = "ready";
    this.step = "";
    this.status();
    this.physics(ready.phase);
    this.log("info", `${name} ready`);
  }

  private teardown(): void {
    this.keepTune();
    this.generation++;
    // The flight controller is going: so is the link to its configurator.
    const plug = this.plug;
    this.plug = null;
    plug?.gone();
    this.craft = null;
    this.tuned = null;
    this.phase = "";
  }

  private setStep(step: string): void {
    this.step = step;
    this.status();
  }

  private fail(why: string): void {
    this.teardown();
    this.state = "failed";
    this.step = why;
    this.status();
    this.log("error", why);
  }

  private status(): void {
    this.host.send({
      ch: "status",
      state: this.state,
      location: this.location,
      vehicle: this.vehicle,
      pad: this.pad,
      step: this.step,
      video: this.video,
      origin: this.origin,
      heading_deg: this.headingDeg,
      payload: null,
    });
  }

  private physics(phase: string): void {
    this.phase = phase;
    this.host.send({ ch: "physics", phase, connected: true, damage: null });
  }

  private log(level: LogMsg["level"], text: string): void {
    this.host.send({ ch: "log", level, source: "session", text });
  }

  /** A line the firmware printed: only what went wrong is worth the page's log. */
  private firmwareSays(line: string, source: "betaflight" | "inav" = "betaflight"): void {
    if (line.includes("###ERROR") || line.includes("failureMode")) {
      this.host.send({ ch: "log", level: "warn", source, text: line });
    }
  }
}
