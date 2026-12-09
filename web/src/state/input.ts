// The pilot's controls as the UI reads them (DESIGN.md §12): the radio's channels, each -1..1
// from channel 1, as last sampled (written at the radio's rate by input/radio.ts), and which
// controller they come from. The 250 Hz stream itself is input/radio.ts's `radio.samples()`.

import { signal } from "alien-signals";

/** -1..1 per channel, from channel 1 (AETR, then AUX). Empty with no controller. */
export const channels = signal<number[]>([]);
/** The controller in use, by name; null with none. */
export const controllerName = signal<string | null>(null);
/** Where the sticks come from. */
export const inputSource = signal<"radio" | "gamepad" | "keyboard" | "touch" | "server" | "none">(
  "none",
);
/** Whether the keyboard flies beside a controller (Keyboard flying on, a controller plugged in):
 * its switches can take over the controller's (input/radio.ts), and a touch screen shows them
 * as buttons (ui/sticks.ts). */
export const keysBeside = signal(false);
/** Whether the player is on a touch screen (input/touch.ts): with no controller, the sticks are
 * on the glass (ui/sticks.ts), and the UI says "tap", not a key. */
export const touchScreen = signal(false);

/** A channel's value (-1..1) as a pulse width, µs. */
export const toUs = (x: number): number => Math.round(1500 + 500 * Math.max(-1, Math.min(1, x)));
