// The player's own settings for a flight controller, kept (DESIGN.md §6.6):
// drone_duels.firmware.tune, line for line, for the web version. That module's docstring has
// the reasons; both are held to test/fixtures/tune.json.
//
// What differs here is only where things are: the dumps come from the simulator's module
// (module.ts's `dump`), and the kept text is the page's to store (net/api.ts, in the browser).

/** The CLI command whose output `changes` compares. */
export const DUMP = "dump all";
const SWITCHES = ["feature", "beeper", "beacon"];
/** Commands in a dump that set nothing of the player's. */
const NOT_SETTINGS = [
  "batch",
  "save",
  "defaults",
  "dump",
  "diff",
  "board_name",
  "manufacturer_id",
  "mcu_id",
  "signature",
];
/** Settings that follow the video system: Betaflight's OSD and video settings, and INAV's OSD
 * layout (its own command). */
const VIDEO_SETTINGS = ["set osd_", "set vcd_", "osd_layout "];
/** The kinds of profile whose settings are a tune: PIDs and their filters, and rates. */
const TUNING_PROFILES = ["profile", "rateprofile"];
/** The master settings that are a tune's: the gyro's filters, and the sticks' smoothing and
 * deadbands. */
const TUNING_MASTER = [
  "set gyro_lpf",
  "set gyro_notch",
  "set dyn_notch_",
  "set simplified_gyro_filter",
  "set rc_smoothing",
  "set deadband",
  "set yaw_deadband",
];
const VIDEO_HEADING = "# video: ";
/** A section's selection: Betaflight's profiles, and INAV's (control and mixer). */
const CONTEXT = /^(profile|rateprofile|battery_profile|control_profile|mixer_profile) \d+$/;

/** A dump, read: each section's commands (the master's under ""), what each switch ends up as,
 * and each kind of profile's selection (the last command that selects one). */
interface Settings {
  lines: Map<string, string[]>;
  switches: Map<string, boolean>;
  selected: Map<string, string>;
}

function read(dump: string): Settings {
  const out: Settings = { lines: new Map([["", []]]), switches: new Map(), selected: new Map() };
  let context = "";
  for (const raw of dump.split(/\r?\n/)) {
    const line = raw.trim().split(/\s+/).join(" ");
    // A comment, the prompt's echo, or the simulator's own prints.
    if (!line || line[0] === "#" || line[0] === "[") continue;
    const space = line.indexOf(" ");
    const word = space < 0 ? line : line.slice(0, space);
    if (NOT_SETTINGS.includes(word)) continue;
    if (CONTEXT.test(line)) {
      context = line;
      out.selected.set(word, line);
      if (!out.lines.has(context)) out.lines.set(context, []);
    } else if (SWITCHES.includes(word) && space > 0) {
      const name = line.slice(space + 1);
      out.switches.set(`${word} ${name.replace(/^-+/, "")}`, !name.startsWith("-"));
    } else {
      out.lines.get(context)!.push(line);
    }
  }
  return out;
}

/** The commands that make the settings of `baseline` (a dump) those of `dump`. */
export function changes(dump: string, baseline: string): string[] {
  const now = read(dump);
  const old = read(baseline);
  const out: string[] = [];
  for (const [key, on] of now.switches) {
    if (old.switches.get(key) === on) continue;
    const space = key.indexOf(" ");
    out.push(`${key.slice(0, space)} ${on ? "" : "-"}${key.slice(space + 1)}`);
  }
  const touched = new Set<string>();
  for (const [context, lines] of now.lines) {
    const had = new Set(old.lines.get(context) ?? []);
    const fresh = lines.filter((line) => !had.has(line));
    if (fresh.length === 0) continue;
    if (context) {
      out.push(context);
      touched.add(context.split(" ", 1)[0]!);
    }
    out.push(...fresh);
  }
  for (const [kind, selection] of now.selected) {
    if (touched.has(kind) || old.selected.get(kind) !== selection) out.push(selection);
  }
  return out;
}

/** The tune in a dump (or a diff) of the player's own: its commands, the rest left out (its
 * ports, receiver, modes and pins would undo what the game needs of the firmware). What it
 * returns reads as itself. */
export function tuning(dump: string): string[] {
  const settings = read(dump);
  const out = settings.lines.get("")!.filter((l) => TUNING_MASTER.some((s) => l.startsWith(s)));
  for (const [context, lines] of settings.lines) {
    const sets = lines.filter((line) => line.startsWith("set "));
    if (TUNING_PROFILES.includes(context.split(" ", 1)[0]!) && sets.length > 0) {
      out.push(context, ...sets);
    }
  }
  for (const kind of TUNING_PROFILES) {
    const selection = settings.selected.get(kind);
    if (selection) out.push(selection);
  }
  return out;
}

const isVideo = (line: string): boolean => VIDEO_SETTINGS.some((s) => line.startsWith(s));

/** A kept text's commands: the vehicle's under "", each video system's under its name. */
function parse(text: string): Map<string, string[]> {
  const out = new Map<string, string[]>([["", []]]);
  let part = "";
  for (const raw of text.split(/\r?\n/)) {
    const line = raw.trim();
    if (line.startsWith(VIDEO_HEADING)) {
      part = line.slice(VIDEO_HEADING.length).trim();
      if (!out.has(part)) out.set(part, []);
    } else if (line && !line.startsWith("#")) {
      out.get(part)!.push(line);
    }
  }
  return out;
}

function format(parts: Map<string, string[]>): string {
  const out = [...(parts.get("") ?? [])];
  for (const [part, lines] of parts) {
    if (part && lines.length) out.push(VIDEO_HEADING + part, ...lines);
  }
  return out.length ? `${out.join("\n")}\n` : "";
}

/** The commands to type in for a video system: the vehicle's, then that system's. */
export function kept(text: string, video: string): string[] {
  const parts = parse(text);
  return [...parts.get("")!, ...(parts.get(video) ?? [])];
}

/** A kept text with `changed` (`changes`, made under `video`) in it: the vehicle's commands
 * and that video system's are these now; another system's stay. */
export function keep(text: string, video: string, changed: readonly string[]): string {
  const parts = parse(text);
  parts.set(
    "",
    changed.filter((line) => !isVideo(line)),
  );
  parts.set(video, changed.filter(isVideo));
  return format(parts);
}

/** A kept text with `lines` (`tuning`) after the vehicle's own: typed in later, they win. The
 * next eeprom made is read back and the text made plain again (session.ts). */
export function add(text: string, lines: readonly string[]): string {
  const parts = parse(text);
  parts.set("", [...parts.get("")!, ...lines]);
  return format(parts);
}
