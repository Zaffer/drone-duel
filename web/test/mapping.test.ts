import { describe, expect, test } from "bun:test";
import cases from "../../tests/fixtures/mapping.json";
import {
  calibrate,
  profileFor,
  switchPos,
  toChannels,
  toFirmware,
  withKeyboard,
} from "../src/input/mapping.ts";
import type { Controller, Vehicle } from "../src/net/protocol.ts";
import type { Calibration } from "../src/state/prefs.ts";

// The cases the server's mapping (drone_duels.rc.mapping) passes too.
const profiles = cases.profiles as unknown as Record<string, Controller>;

describe("mapping", () => {
  test.each(cases.profile_for)("a profile is picked by any of its match strings: $id", (c) => {
    expect(profileFor(c.id, Object.values(profiles))?.id ?? null).toBe(c.profile);
  });

  test.each(cases.calibrate)("calibrate $raw (centred $centred)", (c) => {
    expect(calibrate(c.raw, c.cal, c.centred)).toBeCloseTo(c.out);
  });

  test.each(cases.channels)("$why", (c) => {
    const profile = c.profile ? profiles[c.profile]! : null;
    const got = toChannels(
      c.axes,
      c.buttons,
      profile,
      (c.calibration ?? undefined) as Calibration | undefined,
    );
    expect(got.length).toBe(c.out.length);
    got.forEach((x, i) => expect(x).toBeCloseTo(c.out[i]!));
  });

  test.each(cases.switch_pos)("switch position of $x", (c) => {
    expect(switchPos(c.x ?? undefined)).toBe(c.pos as 0 | 1 | 2);
  });

  test.each(cases.to_firmware)("$why", (c) => {
    expect(toFirmware(c.channels, c.firmware as Vehicle["firmware"]["kind"])).toEqual(c.us);
  });
});

describe("the keyboard beside a controller", () => {
  const radio = [0.5, -0.2, 0.3, 0, -1, 0, -1, -1];
  const none = new Set<string>();

  test("changes nothing until a key is pressed", () => {
    const sw = { armed: false, modePos: 0, arm: false, mode: false };
    expect(withKeyboard(radio, none, sw)).toEqual(radio);
  });

  test("its switches, once taken over, are the keyboard's; the throttle stays the radio's", () => {
    const sw = { armed: true, modePos: 2, arm: true, mode: true };
    const out = withKeyboard(radio, new Set(["KeyW"]), sw);
    expect(out[2]).toBe(0.3);
    expect(out[4]).toBe(1);
    expect(out[5]).toBe(1);
    // Only the arm switch taken over: the radio's mode switch still counts.
    expect(withKeyboard(radio, none, { ...sw, mode: false })[5]).toBe(0);
  });

  test("held keys add to the sticks, within their travel", () => {
    const sw = { armed: false, modePos: 0, arm: false, mode: false };
    const out = withKeyboard(radio, new Set(["ArrowRight", "ArrowDown", "KeyQ"]), sw);
    expect(out[0]).toBe(1);
    expect(out[1]).toBeCloseTo(-1);
    expect(out[3]).toBe(-1);
  });

  test("a controller with fewer than eight channels gets the switches it lacks", () => {
    const sw = { armed: true, modePos: 1, arm: true, mode: true };
    const out = withKeyboard([0, 0, -1, 0], none, sw);
    expect(out).toHaveLength(8);
    expect(out[4]).toBe(1);
    expect(out[5]).toBe(0);
  });
});
