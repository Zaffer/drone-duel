// INAV's Chupito in the web version's session (src/sim/session.ts's `spawnInav`): real INAV 9.1
// (external/web/sim/inav.wasm) and the wing's model (src/sim/wing/), flown through the page's own
// messages as tests/test_session_chupito.py flies the native pair: armed in ANGLE, thrown at full
// throttle, climbing out, seen by INAV's telemetry and OSD; then the radio gone quiet and INAV's
// failsafe flying it home until the sticks move. Time is the test's. Needs INAV built
// (scripts/setup-web.sh); skipped without it.

import { beforeAll, describe, expect, test } from "bun:test";
import type { ContentMsg, OsdMsg, StatusMsg, TelemetryMsg } from "../src/net/protocol.ts";
import { type Outgoing, type SimData, WebSession } from "../src/sim/session.ts";
import data from "./fixtures/sim-data.json";
import { inavModule, simModule } from "./sim-module.ts";

const inav = await inavModule();
const WING = "chupito";
const PLACE = "billy-bishop";
/** Held overhead before the throw (physics.wing.airframe's launch height), m. */
const IN_HAND_M = 1.8;

class Game {
  now = 0;
  readonly out: Outgoing[] = [];
  pose: Float64Array | null = null;
  /** The player's own settings the session gave the page to keep, by vehicle. */
  readonly kept: Record<string, string> = {};
  /** AETR, then the arm switch (CH5), the mode switch (CH6: low ANGLE), RTH, launch. */
  readonly rc = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000];
  readonly session = new WebSession({
    content: data.content as unknown as ContentMsg,
    sim: data.sim as SimData,
    module: async () => (await simModule())!,
    inavModule: async () => inav!,
    send: (m) => this.out.push(m),
    pose: (f) => {
      this.pose = f;
    },
    yield: async () => {},
    groundAlt: async () => 0,
    keepTune: (vehicle, text) => {
      this.kept[vehicle] = text;
    },
  });

  last<C extends Outgoing["ch"]>(ch: C): Extract<Outgoing, { ch: C }> | undefined {
    return this.out.findLast((m) => m.ch === ch) as Extract<Outgoing, { ch: C }> | undefined;
  }

  get status(): StatusMsg {
    return this.last("status")!;
  }

  get telemetry(): TelemetryMsg | undefined {
    return this.last("telemetry");
  }

  get ground(): number {
    return this.status.origin![2];
  }

  get alt(): number {
    return this.pose![3]!;
  }

  get speed(): number {
    const p = this.pose!;
    return Math.hypot(p[8]!, p[9]!, p[10]!);
  }

  async start(video: "analog" | "digital"): Promise<void> {
    this.session.handle({ ch: "video", system: video }, this.now);
    this.session.handle(
      { ch: "session", action: "start", location: PLACE, vehicle: WING, pad: 0, place: null },
      this.now,
    );
    for (let i = 0; i < 400 && this.status.state === "starting"; i++) await Promise.resolve();
  }

  /** `seconds` of the game: sticks at 250 Hz (or none: the radio gone quiet). */
  fly(seconds: number, sticks = true): void {
    for (let i = 0; i < seconds * 250; i++) {
      this.now += 0.004;
      if (sticks) this.session.handle({ ch: "rc", us: this.rc }, this.now);
      this.session.tick(this.now);
    }
  }

  /** Armed in ANGLE, throttle up, thrown, a second of climbing out. */
  launch(): void {
    this.fly(0.5);
    this.rc[4] = 2000;
    this.fly(1);
    expect(this.telemetry?.armed).toBe(true);
    this.rc[2] = 1800; // INAV's launch waits for the throw with the throttle up
    this.fly(1);
    this.session.handle({ ch: "session", action: "throw" }, this.now);
    this.fly(1);
  }

  osdRow(osd: OsdMsg, row: number): string {
    return String.fromCharCode(...osd.codes.slice(row * osd.cols, (row + 1) * osd.cols));
  }
}

describe.skipIf(!inav)("INAV's Chupito in the web version", () => {
  describe("on digital video", () => {
    let game: Game;
    beforeAll(async () => {
      game = new Game();
      await game.start("digital");
    });

    test("starts INAV with its settings, in the hand, ready to arm", () => {
      const steps = game.out.filter((m) => m.ch === "status").map((m) => (m as StatusMsg).step);
      expect(steps).toContain("typing INAV's settings in");
      expect(steps).toContain("starting INAV");
      expect(game.status.state).toBe("ready");
      expect(game.status.vehicle).toBe(WING);
      game.fly(0.2);
      expect(game.alt).toBeCloseTo(game.ground + IN_HAND_M, 1);
      expect(game.last("physics")?.phase).toBe("hand");
      expect(game.out.some((m) => m.ch === "log" && m.level === "error")).toBe(false);
    });

    test("armed, thrown, it climbs out and flies; INAV sees it", () => {
      game.launch();
      const launched = game.alt;
      let top = launched;
      let lowest = launched;
      let fastest = 0;
      for (let i = 0; i < 10; i++) {
        game.fly(0.5);
        top = Math.max(top, game.alt);
        lowest = Math.min(lowest, game.alt);
        fastest = Math.max(fastest, game.speed);
      }
      // From a second after the throw (4.7 m up, still climbing out): never near the ground.
      expect(lowest).toBeGreaterThan(game.ground + 3);
      expect(top).toBeGreaterThan(launched + 15);
      expect(fastest).toBeGreaterThan(12);
      expect(game.pose![16]).toBeGreaterThan(100); // the prop turns
      const t = game.telemetry!;
      expect(t.armed).toBe(true);
      expect(["LAUNCH", "ANGLE"]).toContain(t.mode);
      expect(t.lat).not.toBeNull();
      expect(t.gps_sats).toBeGreaterThan(0);
      expect(t.alt_rel).toBeGreaterThan(10);
      expect(t.groundspeed).toBeGreaterThan(5);
      expect(t.airspeed!).toBeGreaterThan(5);
      expect(t.throttle_pct).toBeGreaterThan(30);
    });

    test("its OSD is Betaflight HD's 53 x 20, TBS's layout", () => {
      const screens = game.out.filter((m) => m.ch === "osd") as OsdMsg[];
      expect(screens.length).toBeGreaterThan(0);
      expect(new Set(screens.map((s) => `${s.font} ${s.cols}x${s.rows}`))).toEqual(
        new Set(["betaflight 53x20"]),
      );
      game.rc[2] = 1500;
      game.fly(6); // INAV's launch ends: ANGLE
      expect(game.telemetry?.mode).toBe("ANGLE");
      expect(game.osdRow(game.last("osd")!, 17).slice(6, 10)).toBe("ANGL");
    });
  });

  test("a setting saved on its configurator's port is kept as the player's own", async () => {
    const game = new Game();
    await game.start("digital");
    let said = "";
    let gone = 0;
    const plug = game.session.configurator(
      (bytes) => {
        said += new TextDecoder().decode(bytes);
      },
      () => gone++,
    )!;
    expect(plug).not.toBeNull();
    const type = (text: string) => {
      plug.write(new TextEncoder().encode(text));
      game.fly(0.3);
    };
    type("#");
    expect(said).toContain("CLI");
    type("set fw_p_pitch = 21\n");
    type("save\n");
    expect(gone).toBe(1); // INAV rebooted: the link went with it
    expect(said).toContain("Rebooting");
    expect(game.kept[WING]).toContain("set fw_p_pitch = 21");
    const tune = game.last("tune");
    expect(tune?.lines).toContain("set fw_p_pitch = 21");
    // It flies on, on the new instance, and the next start boots with the player's setting.
    game.fly(1);
    expect(game.status.state).toBe("ready");
  });

  describe("on analog video", () => {
    test("a lost link is INAV's failsafe, until the sticks move", async () => {
      const game = new Game();
      await game.start("analog");
      expect(game.status.state).toBe("ready");
      game.launch();
      game.fly(6);
      game.rc[2] = 1500;
      game.fly(2);
      expect(game.telemetry?.mode).toBe("ANGLE");

      let lowest = game.alt;
      for (let i = 0; i < 6; i++) {
        game.fly(0.5, false);
        lowest = Math.min(lowest, game.alt);
      }
      expect(game.telemetry?.armed).toBe(true);
      expect(["FAILSAFE", "RTH"]).toContain(game.telemetry!.mode);
      expect(lowest).toBeGreaterThan(game.ground + 10);

      game.fly(2); // the link back, the sticks centred: still INAV's
      expect(["FAILSAFE", "RTH"]).toContain(game.telemetry!.mode);
      game.rc[0] = 1600; // a touch of roll
      game.fly(1);
      game.rc[0] = 1500;
      game.fly(1);
      expect(game.telemetry?.mode).toBe("ANGLE");
      expect(game.alt).toBeGreaterThan(game.ground + 10);

      const screens = game.out.filter((m) => m.ch === "osd") as OsdMsg[];
      expect(new Set(screens.map((s) => `${s.cols}x${s.rows}`))).toEqual(new Set(["30x13"]));
      expect(screens.map((s) => game.osdRow(s, 11).slice(1, 5))).toContain("!FS!");
      expect(game.osdRow(screens.at(-1)!, 11).slice(1, 5)).toBe("ANGL");
    });
  });
});
