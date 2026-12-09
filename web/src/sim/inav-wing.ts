// INAV's wing, whole, in the page: one instance of INAV's module (inav.ts), the flight model
// (wing/), and what a real wing has plugged into its flight controller: a receiver, a ground
// station on MSP (UART2), an air unit taking the OSD over MSP DisplayPort (UART3), as the
// Chupito's CLI settings lay them out (firmware/inav/chupito.cli), and its configurator on UART1.
//
// The game's server runs the same pair apart: INAV SITL plays against the flight model over
// X-Plane's protocol (drone_duels.physics.wing.backend, bridges/xplane.py), a packet each way
// every 4 ms (250 Hz), the model stepping a millisecond at a time between. Here they run in
// lockstep at the same rates: every 4th frame INAV and the model trade a packet's worth
// (`exchange`: INAV's throttle and yokes out, every dataref it reads in), and each frame the
// model steps a millisecond on INAV's last outputs, then INAV runs a millisecond of its clock.
//
// The receiver is X-Plane's joystick, as there (INAV's receiver type SIM): sticks idle (NEUTRAL)
// until the pilot's come, then the pilot's; when they stop (`rcLost`) there is no joystick, so
// INAV's receiver loses its link and INAV's own failsafe flies (RTH, in chupito.cli).

import { INAV_CLI_UART, type Inav, type InavOutputs, type SimField } from "./inav.ts";
import {
  DisplayPort,
  INAV_OSD_GRIDS,
  INAV_TELEMETRY_ASKS,
  inavBlockers,
  inavTelemetry,
  MSP_BOXIDS,
  MSP_DISPLAYPORT,
  MSP_FC_VARIANT,
  MSP_STATUS,
  MspLink,
  MspReader,
  requestV1,
} from "./msp.ts";
import type { Craft, QuadEvents } from "./vehicle.ts";
import type { Wind } from "./weather.ts";

const FRAME_US = 1000;
/** Frames between packets (INAV's 250 Hz with the game's simulator). */
const EXCHANGE_FRAMES = 4;
/** What INAV gets until the pilot's radio speaks: sticks centred, throttle and switches low
 * (disarmed), so it can get ready to arm (drone_duels.physics.wing.backend.NEUTRAL). */
export const NEUTRAL: readonly number[] = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000];
const CHANNELS = 8;
const MSP_UART = 2;
const OSD_UART = 3;
const SERIAL_FRAMES = 5;
const TELEMETRY_FRAMES = 100;
const OSD_POLL_FRAMES = 100;
const OSD_GAP_FRAMES = 50;
const CLI_WRITE = 2048;
/** The air unit's poll: INAV sends its OSD only to one it hears (as the server's AirUnit). */
const OSD_POLL = new Uint8Array([...requestV1(MSP_FC_VARIANT), ...requestV1(MSP_STATUS)]);
const ARM_SWITCH = "arm switch";

/** The flight model as INAV meets it: wing/'s, behind what this needs of it. */
export interface WingModel {
  /** In the hand, flying, on the ground... (physics.wing.aircraft's Phase, by value). */
  readonly phase: string;
  /** Every dataref INAV reads, as X-Plane would give it (bridges/xplane.py's `readings`):
   * `sticks` are the receiver's eight channels, µs, or null with the link lost. */
  readings(sticks: readonly number[] | null): Record<SimField, number>;
  /** What INAV sent last: the controls the model flies on until the next. */
  outputs(out: InavOutputs): void;
  /** One millisecond. */
  step(): void;
  /** Thrown from the hand. */
  throw(): void;
  /** Back in the hand at the start. */
  reset(): void;
  /** The map's ground under it, m above sea level. */
  setGround(alt: number): void;
  setWind(wind: Partial<Wind>, gustNow: boolean): void;
  /** The true pose, protocol.POSE_FIELDS, into `out` (t from the clock's start); false before
   * there is one. */
  pose(out: Float64Array): boolean;
  /** The poses' clock starts again from 0. */
  startClock(): void;
}

export class InavWing implements Craft {
  frames = 0;
  private rcSource: "idle" | "page" | "lost" = "idle";
  private sticks: number[] = [...NEUTRAL];
  private readonly msp = new MspLink();
  private boxes: Uint8Array | null = null;
  private toCli: Uint8Array[] = [];
  configurator: ((bytes: Uint8Array) => void) | null = null;
  private round = new Map<number, Uint8Array>();
  private readonly osdReader = new MspReader();
  private readonly display: DisplayPort;
  private osdFresh = false;
  private osdSent = -OSD_GAP_FRAMES;

  constructor(
    public fc: Inav,
    readonly model: WingModel,
    video: "analog" | "digital",
    private readonly events: QuadEvents,
  ) {
    this.display = new DisplayPort(INAV_OSD_GRIDS[video], video === "analog");
    this.askBoxes();
  }

  private askBoxes(): void {
    this.boxes = null;
    this.msp.ask(MSP_BOXIDS, (boxes) => {
      this.boxes = boxes;
    });
  }

  /** INAV rebooted: `fc` is the new instance, booted. The wing flies on from where it is. */
  reboot(fc: Inav): void {
    this.fc = fc;
    this.msp.reset();
    this.round = new Map();
    this.toCli = [];
    this.askBoxes();
  }

  toConfigurator(bytes: Uint8Array): void {
    this.toCli.push(bytes);
  }

  get phase(): string {
    return this.model.phase;
  }

  get armed(): boolean {
    return this.fc.armed;
  }

  get blocked(): string[] {
    return inavBlockers(this.fc.armingFlags).filter((b) => b !== ARM_SWITCH);
  }

  rc(us: readonly number[]): void {
    const widths = us.slice(0, CHANNELS).map((w) => Math.max(800, Math.min(2200, Math.round(w))));
    for (let i = widths.length; i < CHANNELS; i++) widths.push(NEUTRAL[i]!);
    this.rcSource = "page";
    this.sticks = widths;
  }

  rcLost(): void {
    if (this.rcSource === "page") this.rcSource = "lost";
  }

  /** Back in the hand at the start; INAV flies on (no reboot), as on the server. */
  reset(): void {
    this.model.reset();
  }

  launch(): void {
    this.model.throw();
  }

  setGround(alt: number): void {
    this.model.setGround(alt);
  }

  setWind(wind: Wind, gustNow: boolean): void {
    this.model.setWind(wind, gustNow);
  }

  pose(out: Float64Array): boolean {
    return this.model.pose(out);
  }

  startClock(): void {
    this.model.startClock();
  }

  eeprom(): Uint8Array {
    return this.fc.eeprom();
  }

  frame(): void {
    const { fc, model } = this;
    if (this.frames % EXCHANGE_FRAMES === 0) {
      const sticks = this.rcSource === "lost" ? null : this.sticks;
      model.outputs(fc.exchange(model.readings(sticks)));
    }
    model.step();
    fc.step(FRAME_US);
    this.frames++;
    if (this.frames % SERIAL_FRAMES === 0) this.serial();
  }

  /** The peripherals: the ground station's telemetry rounds, the air unit, the configurator. */
  private serial(): void {
    const { fc, msp } = this;
    if (this.frames % TELEMETRY_FRAMES === 0 && this.boxes && msp.pending === 0) {
      this.round = new Map();
      for (const command of INAV_TELEMETRY_ASKS) {
        msp.ask(command, (reply) => this.reply(command, reply));
      }
    }
    for (const bytes of msp.take()) fc.serialWrite(MSP_UART, bytes);
    msp.feed(fc.serialRead(MSP_UART));

    if (this.frames % OSD_POLL_FRAMES === 0) fc.serialWrite(OSD_UART, OSD_POLL);
    for (const f of this.osdReader.feed(fc.serialRead(OSD_UART))) {
      if (f.command === MSP_DISPLAYPORT && this.display.handle(f.payload)) this.osdFresh = true;
    }
    if (this.osdFresh && this.frames - this.osdSent >= OSD_GAP_FRAMES && this.display.screen) {
      this.osdFresh = false;
      this.osdSent = this.frames;
      this.events.osd(this.display.screen);
    }

    while (this.toCli.length > 0) {
      const next = this.toCli[0]!;
      const took = fc.serialWrite(INAV_CLI_UART, next.subarray(0, CLI_WRITE));
      if (took >= next.length) this.toCli.shift();
      else this.toCli[0] = next.subarray(took);
      if (took < Math.min(next.length, CLI_WRITE)) break;
    }
    this.hearConfigurator();
  }

  hearConfigurator(): void {
    const said = this.fc.serialRead(INAV_CLI_UART);
    if (said.length > 0) this.configurator?.(said.slice());
  }

  private reply(command: number, payload: Uint8Array): void {
    this.round.set(command, payload);
    if (this.round.size < INAV_TELEMETRY_ASKS.length || !this.boxes) return;
    try {
      this.events.telemetry(inavTelemetry(this.round, this.boxes));
    } catch (err) {
      console.warn("INAV telemetry:", err); // a short reply: the next round tries again
    }
  }
}
