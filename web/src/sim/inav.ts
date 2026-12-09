// INAV's WebAssembly module (DESIGN.md §18): INAV 9.1's SITL target built for the page
// (web/wasm/inavweb.c, scripts/inav-web.patch), built by scripts/setup-web.sh beside
// Betaflight's. One instance is one flight controller, on a virtual clock that runs only inside
// `step`. Its simulator link is X-Plane's datarefs, set by `exchange` as INAV's own xplane.c
// takes a packet (drone_duels.bridges.xplane computes the same on the game's server); its
// settings go in through its CLI on UART1, as the server types them (drone_duels.firmware.inav).
//
// The module is standalone, as Betaflight's (module.ts): its WASI calls are answered there, and
// the firmware ending itself (a save reboots it, a failure mode) throws module.ts's
// FirmwareExit.

import { FirmwareExit, wasiImports } from "./module.ts";
import { DUMP } from "./tune.ts";

/** The datarefs INAV reads, in inavweb.c's order (its SIM_ enum): X-Plane's names, as
 * drone_duels.bridges.xplane's `readings` gives them. */
export const SIM_FIELDS = [
  "sim/flightmodel/position/latitude",
  "sim/flightmodel/position/longitude",
  "sim/flightmodel/position/elevation",
  "sim/flightmodel/position/y_agl",
  "sim/flightmodel/position/local_vx",
  "sim/flightmodel/position/local_vy",
  "sim/flightmodel/position/local_vz",
  "sim/flightmodel/position/groundspeed",
  "sim/flightmodel/position/true_airspeed",
  "sim/flightmodel/position/phi",
  "sim/flightmodel/position/theta",
  "sim/flightmodel/position/psi",
  "sim/flightmodel/position/hpath",
  "sim/flightmodel/forces/g_axil",
  "sim/flightmodel/forces/g_side",
  "sim/flightmodel/forces/g_nrml",
  "sim/flightmodel/position/P",
  "sim/flightmodel/position/Q",
  "sim/flightmodel/position/R",
  "sim/weather/barometer_current_inhg",
  "sim/joystick/has_joystick",
  "sim/joystick/joy_mapped_axis_value[2]",
  "sim/joystick/joy_mapped_axis_value[1]",
  "sim/joystick/joy_mapped_axis_value[57]",
  "sim/joystick/joy_mapped_axis_value[3]",
  "sim/joystick/joy_mapped_axis_value[58]",
  "sim/joystick/joy_mapped_axis_value[59]",
  "sim/joystick/joy_mapped_axis_value[60]",
  "sim/joystick/joy_mapped_axis_value[61]",
] as const;

export type SimField = (typeof SIM_FIELDS)[number];

/** What INAV sends a simulator: X-Plane's throttle ratio (0..1, -1 as it starts) and the
 * three yokes (-1..1), the servos by the game's channel map. */
export interface InavOutputs {
  throttle: number;
  yokes: [number, number, number];
}

interface Exports {
  memory: WebAssembly.Memory;
  _initialize?: () => void;
  inw_io: () => number;
  inw_io_size: () => number;
  inw_boot: () => void;
  inw_eeprom: () => number;
  inw_eeprom_size: () => number;
  inw_step: (us: number) => void;
  inw_micros: () => number;
  inw_sim: () => number;
  inw_sim_fields: () => number;
  inw_exchange: () => void;
  inw_outputs: () => number;
  inw_armed: () => number;
  inw_arming_flags: () => number;
  inw_serial_write: (uart: number, len: number) => number;
  inw_serial_read: (uart: number) => number;
}

/** UART1: the CLI and MSP, as a board's USB port (the configurator's). */
export const INAV_CLI_UART = 1;
/** INAV's CLI prompt. */
const PROMPT = "\n# ";

/** The CLI said no to a setting. */
export class InavRejected extends Error {
  constructor(
    readonly command: string,
    readonly reply: string,
  ) {
    super(`INAV rejected ${command}: ${reply}`);
  }
}

/** One instance of the module: one INAV. */
export class Inav {
  private readonly x: Exports;
  private readonly sim: Float64Array;

  constructor(module: WebAssembly.Module, log: (line: string) => void = () => {}) {
    const imports = wasiImports(module, () => this.x.memory, log);
    this.x = new WebAssembly.Instance(module, imports).exports as unknown as Exports;
    this.x._initialize?.();
    if (this.x.inw_sim_fields() !== SIM_FIELDS.length) {
      throw new Error("inav.wasm is another build's: its simulator fields differ");
    }
    this.sim = new Float64Array(this.x.memory.buffer, this.x.inw_sim(), SIM_FIELDS.length);
  }

  private bytes(at: number, length: number): Uint8Array {
    return new Uint8Array(this.x.memory.buffer, at, length);
  }

  /** Boot INAV on `eeprom` (an image from `eeprom()`), or on its defaults. */
  boot(eeprom?: Uint8Array): void {
    if (eeprom) {
      if (eeprom.length !== this.x.inw_eeprom_size()) {
        throw new Error("the eeprom image is another build's");
      }
      this.bytes(this.x.inw_eeprom(), eeprom.length).set(eeprom);
    }
    this.x.inw_boot();
  }

  /** The eeprom as it is now: a copy. */
  eeprom(): Uint8Array {
    return this.bytes(this.x.inw_eeprom(), this.x.inw_eeprom_size()).slice();
  }

  /** INAV on by `us` µs of its own clock. */
  step(us: number): void {
    this.x.inw_step(us);
  }

  /** INAV's clock, µs since it booted. */
  micros(): number {
    return this.x.inw_micros();
  }

  /** One X-Plane packet's worth: `values` by dataref name (a missing one is 0, as X-Plane's
   * answer to an unknown dataref), and what INAV sends back. */
  exchange(values: Readonly<Record<SimField, number>>): InavOutputs {
    // The memory may have grown since: a fresh view each time.
    const sim =
      this.sim.buffer === this.x.memory.buffer
        ? this.sim
        : new Float64Array(this.x.memory.buffer, this.x.inw_sim(), SIM_FIELDS.length);
    for (let i = 0; i < SIM_FIELDS.length; i++) sim[i] = values[SIM_FIELDS[i]!] ?? 0;
    this.x.inw_exchange();
    const out = new Float64Array(this.x.memory.buffer, this.x.inw_outputs(), 4);
    return { throttle: out[0]!, yokes: [out[1]!, out[2]!, out[3]!] };
  }

  get armed(): boolean {
    return this.x.inw_armed() !== 0;
  }

  /** INAV's armingFlags (fc/runtime_config.h), bit by bit: msp.ts's `inavBlockers` names them. */
  get armingFlags(): number {
    return this.x.inw_arming_flags() >>> 0;
  }

  /** Send `data` to UART `uart` (1 is UART1). How many bytes it took. */
  serialWrite(uart: number, data: Uint8Array): number {
    const size = this.x.inw_io_size();
    let took = 0;
    while (took < data.length) {
      const chunk = data.subarray(took, took + size);
      this.bytes(this.x.inw_io(), chunk.length).set(chunk);
      const n = this.x.inw_serial_write(uart, chunk.length);
      took += n;
      if (n < chunk.length) break;
    }
    return took;
  }

  /** What UART `uart` has sent since the last read: a view, good until the next call. */
  serialRead(uart: number): Uint8Array {
    const n = this.x.inw_serial_read(uart);
    return this.bytes(this.x.inw_io(), n);
  }
}

/** INAV with its CLI open on UART1, a line typed at a time and its answer read to the prompt,
 * as the server types into it (drone_duels.firmware.inav.configure). */
class InavCli {
  readonly fc: Inav;
  private readonly decoder = new TextDecoder();

  constructor(module: WebAssembly.Module, log?: (line: string) => void, eeprom?: Uint8Array) {
    this.fc = new Inav(module, log);
    this.fc.boot(eeprom);
    // Its first moment: the boot's own writes to the eeprom, and the serial ports opened.
    this.fc.step(100_000);
    this.ask("#");
  }

  ask(line: string, most = 2000): string {
    const { fc } = this;
    fc.serialWrite(INAV_CLI_UART, new TextEncoder().encode(line));
    let said = "";
    for (let ms = 0; ms < most && !said.endsWith(PROMPT); ms++) {
      fc.step(1000);
      said += this.decoder.decode(fc.serialRead(INAV_CLI_UART), { stream: true });
    }
    if (!said.endsWith(PROMPT)) throw new Error(`INAV's CLI did not answer ${line.trim()}`);
    return said;
  }

  /** A command; its rejection, or null. */
  type(command: string): string | null {
    const reply = this.ask(`${command}\n`);
    return /ERROR|Invalid|Unknown/.test(reply) ? reply.replace(PROMPT, "").trim() : null;
  }

  /** `save`: INAV saves and reboots, and the image it saved is returned. */
  save(): Uint8Array {
    const { fc } = this;
    fc.serialWrite(INAV_CLI_UART, new TextEncoder().encode("save\n"));
    try {
      for (let ms = 0; ms < 5000; ms++) fc.step(1000);
    } catch (err) {
      if (err instanceof FirmwareExit && err.code === 0) return fc.eeprom();
      throw err;
    }
    throw new Error("INAV did not reboot after saving");
  }
}

/** What a start boots INAV on (as module.ts's Configured for Betaflight). */
export interface InavConfigured {
  eeprom: Uint8Array;
  /** INAV's dump of the game's settings alone, to tell the player's from (tune.ts). */
  baseline: string;
  /** What of the player's own commands INAV rejected, or "". */
  refused: string;
}

/** `text` (the game's CLI settings) typed into a fresh INAV, then `kept` (the player's own
 * commands, tune.ts), and saved. Throws on a setting of the game's it rejects; one of the
 * player's is only said. The baseline is INAV's `dump all` between the two. */
export function configureInav(
  module: WebAssembly.Module,
  text: string,
  kept: readonly string[] = [],
  log?: (line: string) => void,
): InavConfigured {
  const cli = new InavCli(module, log);
  for (const command of cliCommands(text)) {
    const no = cli.type(command);
    if (no !== null) throw new InavRejected(command, no);
  }
  const baseline = cli.ask(`${DUMP}\n`, 5000);
  let refused = "";
  for (const command of kept) {
    const no = cli.type(command);
    if (no !== null && !refused) refused = `${command}: ${no}`;
  }
  return { eeprom: cli.save(), baseline, refused };
}

/** INAV's `dump all` of the eeprom image `eeprom`, by an instance of its own: asked on its
 * CLI's port, as its configurator would. */
export function dumpInav(
  module: WebAssembly.Module,
  eeprom: Uint8Array,
  log?: (line: string) => void,
): string {
  return new InavCli(module, log, eeprom).ask(`${DUMP}\n`, 5000);
}

/** The commands in CLI text: each line trimmed, comments and blank lines left out
 * (drone_duels.firmware.inav._commands). */
export function cliCommands(text: string): string[] {
  return text
    .split("\n")
    .map((l) => l.trim())
    .filter((l) => l && !l.startsWith("#"));
}
