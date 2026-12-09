// Betaflight's configurator and the web version's flight controller (src/sim/session.ts,
// DESIGN.md §6.6): its serial port plugged into the quad's UART1, a reboot asked there, and
// what the player saves there kept apart from the game's settings, as the game's server does
// it in tests/test_sitl_betaflight.py and tests/test_sitl_tune.py. Real Betaflight, the
// simulator's module (scripts/setup-web.sh); skipped without it.

import { describe, expect, test } from "bun:test";
import type { ContentMsg, StatusMsg, TelemetryMsg, TuneData } from "../src/net/protocol.ts";
import { MspReader, request } from "../src/sim/msp.ts";
import { type Outgoing, type Plug, type SimData, WebSession } from "../src/sim/session.ts";
import data from "./fixtures/sim-data.json";
import { simModule } from "./sim-module.ts";

const module = await simModule();
const QUAD = "quad5-betaflight";
const MSP_API_VERSION = 1;
const MSP_REBOOT = 68;
const RATE = "set roll_srate = 55";
const text = (s: string) => new TextEncoder().encode(s);

class Bench {
  now = 0;
  readonly out: Outgoing[] = [];
  /** What the host was given to keep, by vehicle. */
  readonly stored: Record<string, string>;
  readonly session: WebSession;
  /** What the configurator's port has sent. */
  said: Uint8Array[] = [];
  plug: Plug | null = null;
  /** Links the flight controller has dropped. */
  dropped = 0;

  constructor(tunes: Record<string, string> = {}) {
    this.stored = { ...tunes };
    this.session = new WebSession({
      content: data.content as unknown as ContentMsg,
      sim: data.sim as SimData,
      module: async () => module!,
      inavModule: async () => {
        throw new Error("no INAV in this test");
      },
      send: (m) => this.out.push(m),
      pose: () => {},
      yield: async () => {},
      groundAlt: async () => 0,
      tunes,
      keepTune: (vehicle, kept) => {
        if (kept) this.stored[vehicle] = kept;
        else delete this.stored[vehicle];
      },
    });
  }

  last<C extends Outgoing["ch"]>(ch: C): Extract<Outgoing, { ch: C }> | undefined {
    return this.out.findLast((m) => m.ch === ch) as Extract<Outgoing, { ch: C }> | undefined;
  }

  get state(): StatusMsg["state"] {
    return this.last("status")!.state;
  }

  async settle(): Promise<void> {
    for (let i = 0; i < 200 && this.state === "starting"; i++) await Promise.resolve();
    for (let i = 0; i < 50; i++) await Promise.resolve();
  }

  async start(video: "analog" | "digital" = "analog"): Promise<void> {
    this.session.handle({ ch: "video", system: video }, this.now);
    this.session.handle(
      { ch: "session", action: "start", location: "billy-bishop", vehicle: QUAD, pad: 0 },
      this.now,
    );
    await this.settle();
  }

  run(seconds: number): void {
    for (let i = 0; i < seconds * 250; i++) {
      this.now += 0.004;
      this.session.tick(this.now);
    }
  }

  connect(): Plug {
    this.said = [];
    this.plug = this.session.configurator(
      (bytes) => this.said.push(bytes),
      () => {
        this.dropped++;
        this.plug = null;
      },
    );
    return this.plug!;
  }

  /** What the port said, as text, and forgotten. */
  heard(): string {
    const all = this.said.map((b) => new TextDecoder().decode(b)).join("");
    this.said = [];
    return all;
  }

  /** Type lines into the CLI (entered first) and run until it has had its say. */
  cli(...lines: string[]): string {
    const plug = this.plug ?? this.connect();
    let said = "";
    for (const line of ["#", ...lines.map((l) => `${l}\r\n`)]) {
      plug.write(text(line));
      this.run(0.5);
      said += this.heard();
    }
    return said;
  }

  logged(what: string): boolean {
    return this.out.some((m) => m.ch === "log" && m.text.includes(what));
  }
}

describe.skipIf(!module)("the configurator's port in the web version", () => {
  test("no flight controller up, nothing to plug into", () => {
    expect(new Bench().session.configurator(() => {})).toBeNull();
  });

  test("MSP, as over USB, and a reboot asked there: a new instance, the session still ready", async () => {
    const bench = new Bench();
    await bench.start();
    bench.run(1);
    const plug = bench.connect();
    plug.write(request(MSP_API_VERSION));
    bench.run(0.2);
    const reader = new MspReader();
    const frames = bench.said.flatMap((b) => reader.feed(b));
    expect(frames.map((f) => f.command)).toEqual([MSP_API_VERSION]);
    expect([...frames[0]!.payload]).toEqual([0, 1, 48]); // MSP protocol 0, API 1.48

    const before = bench.out.length;
    plug.write(request(MSP_REBOOT));
    bench.run(0.5);
    expect(bench.logged("Betaflight is rebooting")).toBe(true);
    expect(bench.state).toBe("ready");
    // It boots as a board does, and is read again: telemetry, and ready to arm in a while.
    bench.run(8);
    const since = bench.out.slice(before);
    expect(since.some((m) => m.ch === "status" && m.state !== "ready")).toBe(false);
    const t = since.findLast((m) => m.ch === "telemetry") as TelemetryMsg;
    expect(t.blockers).toEqual([]);
    expect(since.some((m) => m.ch === "osd")).toBe(true);
    // The link went with it, as a board's USB port does; plugged in again, the new instance
    // answers.
    expect(bench.dropped).toBe(1);
    bench.connect().write(request(MSP_API_VERSION));
    bench.run(0.2);
    expect(bench.said.flatMap((b) => reader.feed(b)).length).toBe(1);
    // Nothing was saved: nothing is kept.
    expect(bench.stored).toEqual({});
    expect(bench.last("tune")).toBeUndefined();
  });

  test("a rate saved in the CLI is kept, typed in again for another video system, and forgotten when the game's are asked back", async () => {
    const bench = new Bench();
    await bench.start();
    bench.run(0.5);
    const said = bench.cli(RATE, "save");
    expect(said).toContain("roll_srate set to 55");
    // Its last word before the link went: its configurator's cue to plug in again.
    expect(said.trimEnd().endsWith("Rebooting")).toBe(true);
    expect(bench.logged("Betaflight is rebooting")).toBe(true);
    const kept = bench.last("tune") as TuneData;
    expect(kept).toEqual({
      ch: "tune",
      vehicle: QUAD,
      video: "analog",
      lines: ["rateprofile 0", RATE, "rateprofile 0"],
    });
    expect(bench.stored[QUAD]).toBe(`rateprofile 0\n${RATE}\nrateprofile 0\n`);
    expect(bench.state).toBe("ready");
    expect(bench.dropped).toBe(1);

    // Digital video: another eeprom, the game's OSD for it and the player's rate after.
    bench.session.handle({ ch: "video", system: "digital" }, bench.now);
    await bench.settle();
    expect(bench.state).toBe("ready");
    bench.run(0.5);
    expect(bench.cli("get roll_srate", "get vcd_video_system")).toMatch(
      /roll_srate = 55[\s\S]*vcd_video_system = HD/,
    );

    // Unplugged with the CLI open: it is left for it (a reboot), and nothing new is kept.
    const reboots = bench.out.filter((m) => m.ch === "log" && m.text.includes("rebooting")).length;
    bench.plug!.close();
    bench.plug = null;
    bench.run(1);
    expect(bench.out.filter((m) => m.ch === "log" && m.text.includes("rebooting")).length).toBe(
      reboots + 1,
    );
    expect(bench.stored[QUAD]).toBe(`rateprofile 0\n${RATE}\nrateprofile 0\n`);

    // The game's settings asked back: it starts again without the player's.
    bench.session.handle({ ch: "tune", action: "reset", vehicle: QUAD }, bench.now);
    await bench.settle();
    expect(bench.state).toBe("ready");
    expect((bench.last("tune") as TuneData).lines).toEqual([]);
    expect(bench.stored).toEqual({});
    bench.run(0.5);
    expect(bench.cli("get roll_srate")).toContain("roll_srate = 67");
  });

  test("what was kept before is typed in from the start", async () => {
    const bench = new Bench({ [QUAD]: `rateprofile 0\n${RATE}\nrateprofile 0\n` });
    await bench.start();
    bench.run(0.5);
    expect(bench.cli("get roll_srate")).toContain("roll_srate = 55");
    bench.session.handle({ ch: "tune", action: "get", vehicle: QUAD }, bench.now);
    expect((bench.last("tune") as TuneData).lines).toEqual([
      "rateprofile 0",
      RATE,
      "rateprofile 0",
    ]);
    // Stopping keeps nothing that was not saved.
    bench.session.handle({ ch: "session", action: "stop" }, bench.now);
    expect(bench.stored[QUAD]).toBe(`rateprofile 0\n${RATE}\nrateprofile 0\n`);
  });

  test("a dump from a quad of the player's own: its tune goes in, its ports and modes nowhere, and what is kept is read back plain", async () => {
    const bench = new Bench({ [QUAD]: `rateprofile 0\n${RATE}\nrateprofile 0\n` });
    await bench.start();
    bench.run(0.5);
    const theirs = [
      "# diff all",
      "defaults nosave",
      "board_name SPEEDYBEEF7V3",
      "resource MOTOR 1 B06",
      "feature -GPS",
      "serial 0 64 115200 57600 0 115200",
      "aux 0 0 1 1300 2100 0 0",
      "set gyro_lpf1_static_hz = 200",
      "set serialrx_provider = CRSF",
      "profile 0",
      "set no_such_setting = 3",
      "profile 1",
      "set p_pitch = 61",
      "profile 0",
      "rateprofile 0",
      "set roll_srate = 77",
      "rateprofile 0",
      "save",
    ].join("\n");
    bench.session.handle({ ch: "tune", action: "import", vehicle: QUAD, text: theirs }, bench.now);
    await bench.settle();
    expect(bench.state).toBe("ready");
    const lines = [
      "set gyro_lpf1_static_hz = 200",
      "profile 1",
      "set p_pitch = 61",
      "rateprofile 0",
      "set roll_srate = 77",
      "profile 0",
      "rateprofile 0",
    ];
    expect((bench.last("tune") as TuneData).lines).toEqual(lines);
    expect(bench.stored[QUAD]).toBe(`${lines.join("\n")}\n`);
    expect(bench.logged("did not take all of your own settings")).toBe(true);
    bench.run(0.5);
    // The later rate won; the game still reads it (its own ports), GPS and all.
    expect(bench.cli("get roll_srate")).toContain("roll_srate = 77");
    bench.plug?.close();
    bench.run(9);
    const t = bench.last("telemetry") as TelemetryMsg;
    expect(t.gps_sats).toBe(12);
    expect(t.blockers).toEqual([]);

    // Nothing of a tune in what was given: nothing changes.
    const before = bench.out.filter((m) => m.ch === "status").length;
    bench.session.handle({ ch: "tune", action: "import", vehicle: QUAD, text: "hello" }, bench.now);
    expect(bench.logged("import: no tune in it")).toBe(true);
    expect(bench.out.filter((m) => m.ch === "status").length).toBe(before);
    expect(bench.stored[QUAD]).toBe(`${lines.join("\n")}\n`);
  });

  test("a command of the player's that Betaflight no longer takes is said, and the rest go in", async () => {
    const bench = new Bench({ [QUAD]: `set gone_setting = 1\nrateprofile 0\n${RATE}\n` });
    await bench.start();
    expect(bench.state).toBe("ready");
    expect(bench.logged("did not take all of your own settings")).toBe(true);
    bench.run(0.5);
    expect(bench.cli("get roll_srate")).toContain("roll_srate = 55");
  });
});
