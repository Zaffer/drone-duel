// The pause and options menu (Esc; DESIGN.md §11), in tabs: Vehicle, Firmware, View, Video,
// Wind, Rifle, Controls, Inputs, Graphics, Audio, Session and Credits; the same from the main menu (no
// flight: Options) as in one. On foot (Shoot Down) not the Vehicle, Firmware, View and Video
// tabs. The sim keeps running while it is open: the firmware and physics are real time.
//
// Vehicle is which one to fly: in flight, picking one switches to it; from the menu it is the
// pick the menu's own column starts on. Firmware (DESIGN.md §6.6) is that vehicle's flight
// controller: its firmware's own configurator (ui/configurator.ts), what of the player's
// settings is kept from it, and the way back to the game's.

import { effect } from "alien-signals";
import { type Flight, sendWind } from "../flight.ts";
import { radio } from "../input/radio.ts";
import { modeVehicles } from "../modes/registry.ts";
import { ownMapKeys, saveOwnMapKeys } from "../net/api.ts";
import { WEB } from "../net/target.ts";
import {
  config,
  content,
  location,
  paused,
  perfOn,
  vehicleId,
  vehicle as vehicleNow,
  view,
  wind,
} from "../state/app.ts";
import { channels, controllerName, inputSource } from "../state/input.ts";
import { type Prefs, prefs, updatePrefs, type ViewId } from "../state/prefs.ts";
import { log, status } from "../state/session.ts";
import { VIEW_NAMES, VIEW_ORDER } from "../views/rigs.ts";
import { vehicleCard } from "./app.ts";
import { calibrationWizard, forgetCalibration } from "./calibrate.ts";
import {
  askTune,
  configuratorFor,
  configuratorName,
  FIRMWARE_NAMES,
  importTune,
  openConfigurator,
  resetTune,
  tune,
  tuneIn,
} from "./configurator.ts";
import { creditsTab } from "./credits.ts";
import { h } from "./h.ts";
import { hotkeyTable, inputsTab, shooterKeys } from "./inputs.ts";

type Tab = { id: string; name: string; body: () => HTMLElement; flight?: boolean };

/** Still air with the standard's turbulence, for the Wind tab before any place is chosen. */
const CALM = {
  speed_ms: 0,
  from_deg: 0,
  turbulence: 1,
  eddy_scale: 1,
  gust_factor: 1,
  gust_every_s: 10,
};

const opt = (label: string, ...ctl: (Node | string)[]) =>
  h("div", { class: "opt" }, h("label", null, label), h("div", { class: "ctl" }, ...ctl));

/** The web version: the player's own Google Maps key, for Google's 3D tiles in flight. The page
 * is public, so it ships none; a key typed here is kept in this browser only (net/api.ts) and
 * billed to its owner. The world reads it as it is built, so the page loads again. */
function ownGoogleKey(): HTMLElement {
  const input = h("input", {
    type: "password",
    placeholder: "none: the free map",
    value: ownMapKeys().google_maps_api_key ?? "",
    autocomplete: "off",
    spellcheck: false,
  }) as HTMLInputElement;
  const use = h(
    "button",
    {
      title: "Keep the key in this browser and load the page again",
      onclick: () => {
        saveOwnMapKeys({ ...ownMapKeys(), google_maps_api_key: input.value.trim() || null });
        window.location.reload();
      },
    },
    "Use",
  );
  return h(
    "div",
    null,
    opt("Google 3D tiles", input, use),
    h(
      "p",
      { class: "opt-note" },
      "Your own Google Maps key (Map Tiles API), kept in this browser only. Google bills its owner for each flight's tiles; leave it empty for the free map.",
    ),
  );
}

function segmented<T extends string>(
  values: [T, string][],
  get: () => T,
  set: (v: T) => void,
): HTMLElement {
  const el = h("div", { class: "seg-ctl" });
  const draw = () =>
    el.replaceChildren(
      ...values.map(([v, label]) =>
        h("button", { class: get() === v ? "on" : "", onclick: () => (set(v), draw()) }, label),
      ),
    );
  draw();
  return el;
}

function slider(
  min: number,
  max: number,
  step: number,
  get: () => number,
  set: (v: number) => void,
  fmt: (v: number) => string,
): Node[] {
  const val = h("span", { class: "val num" }, fmt(get()));
  const input = h("input", {
    type: "range",
    min,
    max,
    step,
    value: String(get()),
  }) as HTMLInputElement;
  input.addEventListener("input", () => {
    set(Number(input.value));
    val.textContent = fmt(Number(input.value));
  });
  return [input, val];
}

function check(get: () => boolean, set: (v: boolean) => void): HTMLInputElement {
  const c = h("input", { type: "checkbox" }) as HTMLInputElement;
  c.checked = get();
  c.addEventListener("change", () => set(c.checked));
  return c;
}

/** "06:30", "12:00 noon" from hours. */
const hourText = (hours: number) => {
  const hh = String(Math.floor(hours)).padStart(2, "0");
  const mm = String(Math.round((hours % 1) * 60)).padStart(2, "0");
  return `${hh}:${mm}${hours === 12 ? " noon" : ""}`;
};

const setP = <K extends keyof Prefs>(k: K, v: Partial<Prefs[K]>) =>
  updatePrefs((p) => ({ ...p, [k]: { ...p[k], ...v } }));

export function openPause(
  root: HTMLElement,
  flight: Flight | null,
  tab = "",
  onQuit?: () => void,
): void {
  if (root.querySelector(".pause")) return;
  paused(true);
  const disposers: (() => void)[] = [];

  const tabs: Tab[] = [
    {
      id: "vehicle",
      name: "Vehicle",
      body: () => {
        // In flight, the mode's vehicles: picking one flies it. From the menu, every vehicle:
        // the pick is the one the menu offers first, and the one Firmware sets up.
        const all = flight ? modeVehicles() : Object.values(content()?.vehicles ?? {});
        const cards = all.map((v) =>
          vehicleCard(v, () => {
            if (flight) {
              flight.switchVehicle(v.id);
              close();
            } else {
              vehicleId(v.id);
              mark();
            }
          }),
        );
        const mark = () =>
          cards.forEach((c, i) => c.classList.toggle("selected", all[i]!.id === vehicleId()));
        mark();
        return h(
          "div",
          null,
          h("h4", null, "Vehicle"),
          h(
            "p",
            { class: "muted" },
            flight
              ? "Switching starts the new vehicle back at the start."
              : "The vehicle to fly. Its flight controller is set up under Firmware.",
          ),
          h("div", { class: "vehicle-list" }, cards),
          h(
            "div",
            { class: "actions" },
            ...(flight
              ? [h("button", { onclick: () => (flight.reset(), close()) }, "Reset to the start")]
              : []),
            ...(shown.some((t) => t.id === "firmware")
              ? [h("button", { onclick: () => select(byId("firmware")) }, "Its firmware")]
              : []),
          ),
        );
      },
    },
    {
      id: "firmware",
      name: "Firmware",
      body: () => {
        // The vehicle picked (Vehicle); with none picked yet, the first there is something to
        // set up for.
        const all = Object.values(content()?.vehicles ?? {});
        const picked =
          vehicleNow() ??
          all.find((v) => configuratorFor(v)) ??
          all.find((v) => v.firmware.kind !== "none") ??
          null;
        const about = h("div");
        const draw = () => {
          if (!picked || picked.firmware.kind === "none") {
            about.replaceChildren(
              h(
                "p",
                { class: "muted" },
                picked
                  ? `${picked.name} has no flight controller: nothing to set up.`
                  : "Nothing here has a flight controller.",
              ),
            );
            return;
          }
          const v = picked;
          const kind = configuratorFor(v);
          const fw = v.firmware.kind;
          const own = h("div");
          // A dump from a quad of the player's own: only its tune is taken (sim/tune.ts).
          const importer = h("div");
          const importBox = () => {
            const area = h("textarea", {
              class: "tune-import num",
              rows: 6,
              spellcheck: false,
              placeholder: "Paste the CLI's diff all or dump all here",
            }) as HTMLTextAreaElement;
            const found = h("span", { class: "muted" });
            const take = h("button", { class: "primary" }, "Import") as HTMLButtonElement;
            let lines: string[] = [];
            const look = () => {
              lines = tuneIn(area.value);
              take.disabled = lines.length === 0;
              found.textContent = !area.value.trim()
                ? ""
                : lines.length > 0
                  ? `${lines.length} commands of a tune in it`
                  : "No tune in it: no PID or rate profile, no filters";
            };
            area.addEventListener("input", look);
            const file = h("input", { type: "file", accept: ".txt,.cli,text/plain" });
            file.hidden = true;
            file.addEventListener("change", () => {
              void (file as HTMLInputElement).files?.[0]?.text().then((text) => {
                area.value = text;
                look();
              });
            });
            take.addEventListener("click", () => {
              importTune(v.id, lines);
              if (flight) close();
              else importer.replaceChildren(closedImport());
            });
            look();
            return h(
              "div",
              null,
              h(
                "p",
                { class: "muted" },
                `From a quad of your own: only its tune is taken (each PID and rate profile, the gyro's filters). Its ports, receiver, modes and pins are left out: the game needs its own.${flight ? " The vehicle starts again at the start." : ""}`,
              ),
              area,
              file,
              h(
                "div",
                { class: "actions" },
                take,
                h("button", { onclick: () => file.click() }, "Load a file"),
                h("button", { onclick: () => importer.replaceChildren(closedImport()) }, "Cancel"),
                found,
              ),
            );
          };
          const closedImport = () =>
            h(
              "div",
              { class: "actions" },
              h(
                "button",
                { onclick: () => importer.replaceChildren(importBox()) },
                "Import a dump…",
              ),
            );
          importer.replaceChildren(closedImport());
          about.replaceChildren(
            opt(
              "Vehicle",
              v.name,
              h("button", { onclick: () => select(byId("vehicle")) }, "Change"),
            ),
            opt("Flight controller", h("span", { class: "num" }, FIRMWARE_NAMES[fw])),
            ...(kind
              ? [
                  h(
                    "p",
                    { class: "muted" },
                    "Rates, PIDs, filters, modes, the OSD and the rest are set in the firmware's own configurator, connected to this flight controller as over USB. What you save there is kept as your own settings, on top of the game's.",
                  ),
                  h(
                    "div",
                    { class: "actions" },
                    h(
                      "button",
                      {
                        class: "primary",
                        onclick: () => {
                          close();
                          openConfigurator(
                            root,
                            kind,
                            flight
                              ? {}
                              : { bench: v.id, closed: () => openPause(root, null, "firmware") },
                          );
                        },
                      },
                      `Open ${configuratorName(kind)}`,
                    ),
                  ),
                  h("h4", { style: "margin-top:18px" }, "Your own settings"),
                  own,
                  // A dump's tune is told by Betaflight's names (sim/tune.ts's `tuning`).
                  ...(fw === "betaflight" ? [importer] : []),
                ]
              : [
                  h(
                    "p",
                    { class: "muted" },
                    fw === "ardupilot-copter"
                      ? `ArduCopter is set up from a ground station: QGroundControl finds it on UDP ${config()?.qgc_port ?? 14550} while it flies (its parameters, and missions).`
                      : fw === "betaflight"
                        ? "Betaflight's configurator is not built here: scripts/setup-configurator.sh builds it."
                        : fw === "inav"
                          ? WEB
                            ? "INAV's configurator is not built here: scripts/setup-inav-configurator.sh builds it."
                            : "INAV's configurator is in the web version (uv run duels web)."
                          : `${FIRMWARE_NAMES[fw]} has no configurator in the game yet.`,
                  ),
                ]),
          );
          if (!kind) return;
          askTune(v.id);
          drawOwn = () => {
            const kept = tune()?.vehicle === v.id ? (tune()?.lines ?? []) : [];
            if (kept.length === 0) {
              own.replaceChildren(
                h("p", { class: "muted" }, "None: the game's settings as they come."),
              );
              return;
            }
            let armed = false;
            const back = h(
              "button",
              {
                title: flight
                  ? "Forget them; the vehicle starts again at the start"
                  : "Forget them",
                onclick: () => {
                  if (!armed) {
                    armed = true;
                    back.textContent = `Click again to forget all ${kept.length}`;
                    return;
                  }
                  resetTune(v.id);
                  if (flight) close();
                },
              },
              "Back to the game's settings",
            );
            own.replaceChildren(
              h(
                "p",
                { class: "muted" },
                "As the firmware's own commands, typed in after the game's settings whenever those change.",
              ),
              h(
                "div",
                { class: "tune-lines num" },
                kept.map((line) => h("div", null, line)),
              ),
              h("div", { class: "actions" }, back),
            );
          };
          drawOwn();
        };
        let drawOwn = () => {};
        disposers.push(effect(() => (tune(), drawOwn())));
        draw();
        return h("div", null, h("h4", null, "Firmware"), about);
      },
    },
    {
      id: "view",
      name: "View",
      body: () =>
        h(
          "div",
          null,
          h("h4", null, "View"),
          opt(
            "View now",
            segmented(
              VIEW_ORDER.map((v) => [v, VIEW_NAMES[v]] as [ViewId, string]),
              () => view(),
              (v) => view(v),
            ),
          ),
          opt(
            "First view",
            segmented(
              VIEW_ORDER.map((v) => [v, VIEW_NAMES[v]] as [ViewId, string]),
              () => prefs().view.initial,
              (v) => setP("view", { initial: v }),
            ),
          ),
          opt(
            "Chase distance",
            ...slider(
              2,
              12,
              0.5,
              () => prefs().view.chaseDistance,
              (v) => setP("view", { chaseDistance: v }),
              (v) => `${v} m`,
            ),
          ),
          opt(
            "Field of view",
            ...slider(
              40,
              100,
              1,
              () => prefs().view.fovDeg,
              (v) => setP("view", { fovDeg: v }),
              (v) => `${v}°`,
            ),
          ),
          opt(
            "Minimap",
            check(
              () => prefs().hud.minimap,
              (v) => setP("hud", { minimap: v }),
            ),
          ),
          opt(
            "Dials (not in FPV)",
            check(
              () => prefs().hud.dials,
              (v) => setP("hud", { dials: v }),
            ),
          ),
        ),
    },
    {
      id: "video",
      name: "Video",
      body: () =>
        h(
          "div",
          null,
          h("h4", null, "Video"),
          h(
            "p",
            { class: "muted" },
            "Analog: NTSC over a 5.8 GHz FM link, the OSD chip's 30×16 grid. Digital: a clean 16:9 picture with an HD OSD. Changing it restarts the vehicle at the start: the firmware sets its OSD grid as it boots.",
          ),
          opt(
            "Video system",
            segmented(
              [
                ["analog", "Analog"],
                ["digital", "Digital"],
              ],
              () => prefs().video.system,
              (v) => setP("video", { system: v }),
            ),
          ),
          opt(
            "Analog picture",
            segmented(
              [
                ["auto", "Auto"],
                ["full", "Full"],
                ["light", "Light"],
              ],
              () => prefs().video.analog,
              (v) => setP("video", { analog: v }),
            ),
          ),
          h(
            "p",
            { class: "muted" },
            "Full simulates the radio and the receiver whole and wants a desktop's graphics card. Light keeps the signal's noise and the decoder's filters and runs on a phone. Auto: light on a phone or tablet, full elsewhere.",
          ),
          opt(
            "VTX power",
            ...slider(
              25,
              800,
              25,
              () => prefs().video.vtxMw,
              (v) => setP("video", { vtxMw: v }),
              (v) => `${v} mW`,
            ),
          ),
          opt(
            "OSD",
            check(
              () => prefs().video.osd,
              (v) => setP("video", { osd: v }),
            ),
          ),
          opt(
            "Camera tilt",
            ...slider(
              -1,
              60,
              1,
              () => prefs().video.tiltDeg ?? -1,
              (v) => setP("video", { tiltDeg: v < 0 ? null : v }),
              (v) => (v < 0 ? "airframe's" : `${v}°`),
            ),
          ),
        ),
    },
    {
      id: "wind",
      name: "Wind",
      body: () => {
        const w = () => wind() ?? location()?.wind ?? CALM;
        const set = (c: Partial<ReturnType<typeof w>>) => {
          wind({ ...w(), ...c });
          sendWind();
        };
        const turbulence = (v: number) =>
          v === 0
            ? "none"
            : `×${v.toFixed(1)}, ${v < 1.5 ? "light" : v < 2.5 ? "moderate" : "severe"}`;
        return h(
          "div",
          null,
          h("h4", null, "Wind"),
          h(
            "p",
            { class: "muted" },
            "MIL-F-8785C: the wind at 6 m, less near the ground, Dryden turbulence felt over the airframe's span. At ×1 the turbulence alone gusts as a weather report has it for open country (1.3 to 1.5 times the mean), so extra gusts start off. Changes reach the physics at once.",
          ),
          opt(
            "Speed",
            ...slider(
              0,
              20,
              0.5,
              () => w().speed_ms,
              (v) => set({ speed_ms: v }),
              (v) => `${v} m/s`,
            ),
          ),
          opt(
            "From",
            ...slider(
              0,
              355,
              5,
              () => w().from_deg,
              (v) => set({ from_deg: v }),
              (v) => `${v}°`,
            ),
          ),
          opt(
            "Turbulence",
            ...slider(
              0,
              3,
              0.1,
              () => w().turbulence,
              (v) => set({ turbulence: v }),
              turbulence,
            ),
          ),
          opt(
            "Eddy size",
            ...slider(
              0.25,
              4,
              0.25,
              () => w().eddy_scale,
              (v) => set({ eddy_scale: v }),
              (v) => `×${v}${v > 1 ? ", rolling" : v < 1 ? ", choppy" : ""}`,
            ),
          ),
          opt(
            "Gusts",
            ...slider(
              1,
              2.5,
              0.05,
              () => w().gust_factor,
              (v) => set({ gust_factor: v }),
              (v) => (v <= 1 ? "off" : `${v.toFixed(2)}×, to ${(w().speed_ms * v).toFixed(1)} m/s`),
            ),
          ),
          opt(
            "A gust every",
            ...slider(
              2,
              120,
              1,
              () => w().gust_every_s,
              (v) => set({ gust_every_s: v }),
              (v) => `${v} s`,
            ),
          ),
          h(
            "div",
            { class: "actions" },
            h("button", { onclick: () => sendWind(true) }, "Gust now (G)"),
            h(
              "button",
              {
                onclick: () => {
                  const here = location()?.wind;
                  if (here) set(here);
                  select(current);
                },
              },
              "The place's own wind",
            ),
          ),
        );
      },
    },
    {
      id: "rifle",
      name: "Rifle",
      body: () =>
        h(
          "div",
          null,
          h("h4", null, "Rifle (Shoot Down)"),
          opt(
            "Sight",
            segmented<"holo" | "irons">(
              [
                ["holo", "Holographic"],
                ["irons", "Iron sights"],
              ],
              () => prefs().shoot.sight,
              (v) => setP("shoot", { sight: v }),
            ),
          ),
          opt(
            "Holo brightness",
            ...slider(
              0,
              1,
              0.05,
              () => prefs().shoot.holoBright,
              (v) => setP("shoot", { holoBright: v }),
              (v) => `${Math.round(v * 100)}%`,
            ),
          ),
          opt(
            "Tracers",
            segmented<Prefs["shoot"]["tracers"]>(
              [
                ["loaded", "As loaded"],
                ["every", "Every round"],
                ["none", "None"],
              ],
              () => prefs().shoot.tracers,
              (v) => setP("shoot", { tracers: v }),
            ),
          ),
          opt(
            "Aiming",
            segmented<"hold" | "toggle">(
              [
                ["hold", "Hold to aim"],
                ["toggle", "Press to aim"],
              ],
              () => (prefs().shoot.adsHold ? "hold" : "toggle"),
              (v) => setP("shoot", { adsHold: v === "hold" }),
            ),
          ),
          opt(
            "Mouse",
            ...slider(
              0.2,
              4,
              0.05,
              () => prefs().shoot.mouseMrad,
              (v) => setP("shoot", { mouseMrad: v }),
              (v) => `${v.toFixed(2)} mrad a count`,
            ),
          ),
          opt(
            "Gamepad",
            ...slider(
              40,
              360,
              5,
              () => prefs().shoot.padDegS,
              (v) => setP("shoot", { padDegS: v }),
              (v) => `${v.toFixed(0)}°/s at full stick`,
            ),
          ),
          opt(
            "On the sight",
            ...slider(
              0.5,
              1,
              0.05,
              () => prefs().shoot.adsZoom,
              (v) => setP("shoot", { adsZoom: v }),
              (v) => (v >= 0.999 ? "no zoom" : `view ${Math.round(v * 100)}% wide`),
            ),
          ),
          opt(
            "Wind meter",
            check(
              () => prefs().shoot.windMeter,
              (v) => setP("shoot", { windMeter: v }),
            ),
          ),
          h("h4", { style: "margin-top:18px" }, "Keys"),
          hotkeyTable(shooterKeys()),
        ),
    },
    {
      id: "controls",
      name: "Controls",
      body: () => {
        const bars = h("div", { class: "ch-bars" });
        const who = h("span", { class: "num" });
        const wizardHost = h("div");
        disposers.push(
          effect(() => {
            const ch = channels();
            who.textContent = `${controllerName() ?? "none"}${inputSource() === "server" ? " (read by the server, through Linux)" : ""}`;
            bars.replaceChildren(
              ...ch
                .slice(0, 8)
                .map((v, i) =>
                  h(
                    "div",
                    { class: "ch-bar" },
                    h(
                      "div",
                      { class: "track" },
                      h("div", { class: "fill", style: `height:${((v + 1) / 2) * 100}%` }),
                    ),
                    `CH${i + 1}`,
                  ),
                ),
            );
          }),
        );
        const id = () => radio.raw?.id ?? "";
        return h(
          "div",
          null,
          h("h4", null, "Controls"),
          opt("Controller", who),
          bars,
          h(
            "p",
            { class: "muted" },
            "Channels: 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 arm, 6 flight mode, 8 launch (the wing). Profiles for the LiteRadio 2, TX15 and T8L are built in; calibrate any radio once and it is kept.",
          ),
          h(
            "div",
            { class: "actions" },
            h(
              "button",
              {
                class: "primary",
                onclick: () =>
                  wizardHost.replaceChildren(calibrationWizard(() => wizardHost.replaceChildren())),
              },
              "Calibrate",
            ),
            h("button", { onclick: () => forgetCalibration(id()) }, "Use the profile"),
          ),
          wizardHost,
          opt(
            "Keyboard flying",
            check(
              () => radio.keyboard,
              (v) => (radio.keyboard = v),
            ),
            h(
              "span",
              { class: "muted" },
              "W/S throttle, arrows, Q/E yaw, Enter arm, M mode. With a controller, beside it: its sticks fly, and Enter and M take its arm and mode switches over once pressed (a touch screen shows them as buttons), for a radio whose switch Chrome cannot read.",
            ),
          ),
        );
      },
    },
    { id: "inputs", name: "Inputs", body: inputsTab },
    {
      id: "graphics",
      name: "Graphics",
      body: () =>
        h(
          "div",
          null,
          h("h4", null, "Graphics"),
          opt(
            "Map",
            h(
              "span",
              null,
              config()?.map_keys.google_maps_api_key
                ? "Google Photorealistic 3D Tiles in flight; the free globe in the menus"
                : config()?.map_keys.cesium_ion_token
                  ? "Cesium ion"
                  : WEB
                    ? "Esri imagery"
                    : "Esri imagery (set GOOGLE_MAPS_API_KEY in .env.local for 3D tiles)",
            ),
          ),
          ...(WEB ? [ownGoogleKey()] : []),
          opt(
            "Detail",
            segmented(
              [
                ["low", "Low"],
                ["medium", "Medium"],
                ["high", "High"],
              ],
              () => prefs().graphics.quality,
              (v) => setP("graphics", { quality: v }),
            ),
            h(
              "span",
              { class: "muted" },
              "How finely the ground is drawn. Each step down is a level of the map coarser, near and far: softer, and lighter on a phone",
            ),
          ),
          opt(
            "Performance panel",
            check(
              () => perfOn(),
              (v) => perfOn(v),
            ),
            h("span", { class: "muted" }, "The frame rate and where each frame's time goes (P)"),
          ),
          opt(
            "Time of day",
            ...slider(
              -0.5,
              23.5,
              0.5,
              () => prefs().graphics.timeOfDay ?? -0.5,
              (v) => setP("graphics", { timeOfDay: v < 0 ? null : v }),
              (v) => (v < 0 ? "real time" : `${hourText(v)} local`),
            ),
          ),
          opt(
            "Units",
            segmented(
              [
                ["metric", "Metric"],
                ["imperial", "Imperial"],
              ],
              () => prefs().hud.units,
              (v) => setP("hud", { units: v }),
            ),
          ),
        ),
    },
    {
      id: "audio",
      name: "Audio",
      body: () =>
        h(
          "div",
          null,
          h("h4", null, "Audio"),
          opt(
            "Sound",
            check(
              () => prefs().audio.on,
              (v) => setP("audio", { on: v }),
            ),
          ),
          opt(
            "Volume",
            ...slider(
              0,
              1,
              0.05,
              () => prefs().audio.master,
              (v) => setP("audio", { master: v }),
              (v) => `${Math.round(v * 100)}%`,
            ),
          ),
          opt(
            "Motors",
            ...slider(
              0,
              1,
              0.05,
              () => prefs().audio.motors,
              (v) => setP("audio", { motors: v }),
              (v) => `${Math.round(v * 100)}%`,
            ),
          ),
          opt(
            "Effects",
            ...slider(
              0,
              1,
              0.05,
              () => prefs().audio.effects,
              (v) => setP("audio", { effects: v }),
              (v) => `${Math.round(v * 100)}%`,
            ),
          ),
        ),
    },
    {
      id: "session",
      name: "Session",
      body: () =>
        h(
          "div",
          null,
          h("h4", null, "Session"),
          opt(
            "Vehicle",
            h(
              "span",
              { class: "num" },
              `${status().vehicle ?? "-"} · ${status().state}${status().step ? ` · ${status().step}` : ""}`,
            ),
          ),
          ...(WEB
            ? []
            : [
                opt(
                  "QGroundControl",
                  h(
                    "span",
                    { class: "num" },
                    `UDP ${config()?.qgc_port ?? 14550}: plan and upload missions; the Map view draws them`,
                  ),
                ),
              ]),
          opt(
            "Player name",
            (() => {
              const input = h("input", { value: prefs().player.name }) as HTMLInputElement;
              input.addEventListener("change", () =>
                setP("player", { name: input.value.trim() || "Pilot" }),
              );
              return input;
            })(),
          ),
          h("h4", { style: "margin-top:18px" }, "Log"),
          h(
            "div",
            {
              class: "num",
              style: "font-size:12px; max-height: 220px; overflow:auto; color: var(--muted)",
            },
            log()
              .slice(-30)
              .map((l) =>
                h(
                  "div",
                  { style: l.level === "error" ? "color: var(--rose)" : "" },
                  `${l.source}: ${l.text}`,
                ),
              ),
          ),
        ),
    },
    { id: "credits", name: "Credits", body: creditsTab },
  ];

  const onFoot = flight?.ownsView ?? false;
  // The web version has no Shoot Down, so no rifle to set.
  const shown = tabs.filter(
    (t) =>
      (flight || !t.flight) &&
      !(onFoot && ["vehicle", "firmware", "view", "video"].includes(t.id)) &&
      !(WEB && t.id === "rifle"),
  );
  let current = shown.find((t) => t.id === tab) ?? shown[0]!;
  const body = h("div", { class: "tab-body" });
  const buttons = shown.map((t) => h("button", { onclick: () => select(t) }, t.name));
  const byId = (id: string): Tab => shown.find((t) => t.id === id)!;
  const select = (t: Tab) => {
    current = t;
    for (const d of disposers.splice(0)) d();
    buttons.forEach((b, i) => b.classList.toggle("active", shown[i] === t));
    body.replaceChildren(t.body());
  };
  const close = () => {
    for (const d of disposers.splice(0)) d();
    overlay.remove();
    window.removeEventListener("keydown", onKey, { capture: true });
    paused(false);
  };
  const onKey = (e: KeyboardEvent) => {
    if (e.key === "Escape") {
      e.stopImmediatePropagation();
      close();
    }
  };
  const bottom = h(
    "div",
    { class: "bottom" },
    h("button", { class: "primary", onclick: close }, flight ? "Resume" : "Done"),
    ...(flight && onQuit ? [h("button", { onclick: () => (close(), onQuit()) }, "Quit")] : []),
  );
  const overlay = h(
    "div",
    { class: "pause", onclick: (e: Event) => e.target === overlay && close() },
    h(
      "div",
      { class: "pause-box panel" },
      h("div", { class: "tabs" }, h("h3", null, flight ? "Paused" : "Options"), buttons, bottom),
      body,
    ),
  );
  root.append(overlay);
  window.addEventListener("keydown", onKey, { capture: true });
  select(current);
}
