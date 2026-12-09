// The player's own flight controller settings, kept as commands (src/sim/tune.ts): the cases
// drone_duels.firmware.tune is held to as well (tests/test_tune.py).

import { describe, expect, test } from "bun:test";
import { add, changes, keep, kept, tuning } from "../src/sim/tune.ts";
import cases from "./fixtures/tune.json";

describe("what the player changed, from two dumps", () => {
  for (const c of cases.changes) {
    test(c.name, () => expect(changes(c.dump, c.baseline)).toEqual(c.changes));
  }
});

describe("kept by video system", () => {
  for (const c of cases.kept) {
    test(c.name, () => {
      const after = keep(c.text, c.video, c.changed);
      expect(after).toBe(c.after);
      for (const [video, lines] of Object.entries(c.lines)) {
        expect(kept(after, video)).toEqual(lines);
      }
    });
  }
});

describe("the tune in a dump of the player's own", () => {
  for (const c of cases.tuning) {
    test(c.name, () => expect(tuning(c.dump)).toEqual(c.tuning));
  }
  for (const c of cases.added) {
    test(c.name, () => expect(add(c.text, c.lines)).toBe(c.after));
  }
});
