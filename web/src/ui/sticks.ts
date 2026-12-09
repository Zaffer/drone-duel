// The touch screen's controls in flight (DESIGN.md §11, §12): two sticks along the bottom, each
// the whole of its side of the screen to a thumb, and between them the radio's switches as
// buttons: Arm and the flight mode for an aircraft (and Throw for a hand-launched wing, T's
// job), the handbrake for the truck. Shown while the
// sticks on the glass are what flies (`inputSource` "touch": no controller, a touch screen); a
// radio or a gamepad plugged into the phone takes over and they go, all but the switches when
// Keyboard flying is on (`keysBeside`: they stand in for Enter and M beside the controller). Their
// state and what a thumb does to it are input/touch.ts.
//
// A thumb hides its stick, and glass has no centre to feel: so each stick has two gauges where the
// thumb is not, its left and right travel above it and its up and down on the side towards the
// middle of the screen, each lit at its centre while the stick is there; and a phone that can
// buzzes as a sprung axis comes back through its centre, a detent to feel.

import { effect } from "alien-signals";
import { startMode } from "../input/mapping.ts";
import { radio } from "../input/radio.ts";
import { type Stick, touch } from "../input/touch.ts";
import { vehicle } from "../state/app.ts";
import { inputSource, keysBeside, touchScreen } from "../state/input.ts";
import { h } from "./h.ts";

/** The knob's travel from the centre, as a share of the stick's width (ui.css: the knob is 38%
 * of it, and stops at the rim). */
const THROW = 0.31;

type Side = "left" | "right";

/** Within this of its centre an axis counts as centred: its gauge lights there. */
const CENTRE = 0.04;

/** A gauge of one axis: a track with a tick at its centre and a bar from there to the stick. */
function gauge(axis: "x" | "y") {
  const fill = h("div", { class: "fill" });
  const el = h("div", { class: `gauge g${axis}` }, fill, h("div", { class: "mid" }));
  let centred: boolean | null = null;
  return {
    el,
    /** The axis at `v` (-1..1). Returns whether it came into its centre just now. */
    set(v: number): boolean {
      const from = `${50 + Math.min(v, 0) * 50}%`;
      const size = `${Math.abs(v) * 50}%`;
      if (axis === "x") {
        fill.style.left = from;
        fill.style.width = size;
      } else {
        fill.style.bottom = from;
        fill.style.height = size;
      }
      const now = Math.abs(v) < CENTRE;
      const arrived = now && centred === false;
      if (now !== centred) el.classList.toggle("centred", now);
      centred = now;
      return arrived;
    },
  };
}

/** A short buzz, where the phone has one (Android's Chrome; not iOS). */
const detent = () => navigator.vibrate?.(8);

/** `onThrow`: the Throw button's (a hand-launched wing's T). */
export function mountSticks(host: HTMLElement, onThrow: () => void = () => {}): () => void {
  const abort = new AbortController();
  const { signal } = abort;

  const stick = (side: Side) => {
    const knob = h("div", { class: "knob" });
    const gx = gauge("x");
    const gy = gauge("y");
    const ring = h("div", { class: "stick" }, knob, gx.el, gy.el);
    const zone = h("div", { class: `stick-zone ${side}` }, ring);
    const throwPx = () => ring.clientWidth * THROW;
    const draw = () => {
      const t = throwPx();
      const s = touch[side];
      knob.style.transform = `translate(${s.x * t}px, ${-s.y * t}px)`;
      const xIn = gx.set(s.x);
      const yIn = gy.set(s.y);
      // The detent: a held stick's sprung axis brought back to its centre (a throttle that
      // stays has none; a let-go stick springs back by itself).
      const sprungY = side === "right" || touch.sprung;
      if (held && (xIn || (yIn && sprungY))) detent();
    };
    /** The thumb on this stick: its pointer, where it came down, and the stick then. */
    let held: { id: number; x: number; y: number; from: Stick } | null = null;
    zone.addEventListener(
      "pointerdown",
      (e) => {
        if (held) return;
        e.preventDefault();
        zone.setPointerCapture(e.pointerId);
        held = { id: e.pointerId, x: e.clientX, y: e.clientY, from: { ...touch[side] } };
        ring.classList.add("held");
      },
      { signal },
    );
    zone.addEventListener(
      "pointermove",
      (e) => {
        if (held?.id !== e.pointerId) return;
        touch.drag(side, held.from, e.clientX - held.x, e.clientY - held.y, throwPx());
        draw();
      },
      { signal },
    );
    const up = (e: PointerEvent) => {
      if (held?.id !== e.pointerId) return;
      held = null;
      ring.classList.remove("held");
      touch.release(side);
      draw();
    };
    zone.addEventListener("pointerup", up, { signal });
    zone.addEventListener("pointercancel", up, { signal });
    // A long press is not a menu here.
    zone.addEventListener("contextmenu", (e) => e.preventDefault(), { signal });
    return { zone, draw };
  };

  const left = stick("left");
  const right = stick("right");

  const arm = h("button", { class: "tbtn arm" }, "Arm");
  const mode = h("button", { class: "tbtn mode" });
  const brake = h("button", { class: "tbtn brake" }, "Brake");
  const toss = h("button", { class: "tbtn throw" }, "Throw");
  toss.addEventListener("click", onThrow, { signal });
  /** Whether the buttons stand in for the keyboard's switches beside a controller (Keyboard
   * flying on), not for the sticks on the glass. */
  const forKeys = () => inputSource() !== "touch";
  const drawSwitches = () => {
    const keys = forKeys();
    const sw = radio.switches;
    const armed = keys ? sw.arm && sw.armed : touch.armed;
    const pos = keys ? sw.modePos : touch.modePos;
    arm.classList.toggle("on", armed);
    arm.textContent = armed ? "Disarm" : "Arm";
    mode.textContent =
      keys && !sw.mode ? "Mode" : (vehicle()?.aux?.modes[pos] ?? `Mode ${pos + 1}`);
    brake.classList.toggle("on", touch.handbrake);
  };
  arm.addEventListener(
    "click",
    () => {
      if (forKeys()) radio.toggleArm();
      else touch.armed = !touch.armed;
      drawSwitches();
    },
    { signal },
  );
  mode.addEventListener(
    "click",
    () => {
      if (forKeys()) radio.stepMode();
      else touch.modePos = (touch.modePos + 1) % 3;
      drawSwitches();
    },
    { signal },
  );
  const hold = (on: boolean) => (e: PointerEvent) => {
    if (on) brake.setPointerCapture(e.pointerId);
    touch.handbrake = on;
    drawSwitches();
  };
  brake.addEventListener("pointerdown", hold(true), { signal });
  brake.addEventListener("pointerup", hold(false), { signal });
  brake.addEventListener("pointercancel", hold(false), { signal });
  brake.addEventListener("contextmenu", (e) => e.preventDefault(), { signal });

  const buttons = h("div", { class: "touch-buttons" }, arm, mode, toss, brake);
  const root = h("div", { class: "touch-controls" }, left.zone, buttons, right.zone);
  host.append(root);

  const disposers = [
    // Each vehicle starts as a radio just switched on: disarmed, the throttle down (the truck's
    // at its centre).
    effect(() => {
      const v = vehicle();
      const ground = v?.kind === "ground";
      touch.reset(ground, startMode(v?.aux?.modes ?? []));
      arm.hidden = ground || !v?.aux;
      mode.hidden = ground || !v?.aux?.mode || v.aux.modes.length < 2;
      brake.hidden = !ground;
      toss.hidden = v?.launch !== "hand";
      drawSwitches();
      left.draw();
      right.draw();
    }),
    effect(() => {
      const on = inputSource() === "touch";
      // Beside a controller on a touch screen: the switches alone, for want of Enter and M.
      const switchesOnly = !on && keysBeside() && touchScreen();
      root.hidden = !on && !switchesOnly;
      root.classList.toggle("switches-only", switchesOnly);
      left.zone.hidden = !on;
      right.zone.hidden = !on;
      drawSwitches();
      // The HUD makes room (ui.css): the bottom corners are the thumbs'.
      document.documentElement.classList.toggle("touch-sticks", on);
      if (on) {
        left.draw();
        right.draw();
      }
    }),
  ];
  const redraw = () => {
    left.draw();
    right.draw();
    drawSwitches();
  };
  window.addEventListener("resize", redraw, { signal });
  touch.onChange = redraw;
  radio.onSwitches = drawSwitches;

  return () => {
    abort.abort();
    touch.onChange = null;
    radio.onSwitches = null;
    for (const d of disposers) d();
    document.documentElement.classList.remove("touch-sticks");
    touch.reset(false);
    root.remove();
  };
}
