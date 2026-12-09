// Credits (Options → Credits; DESIGN.md §11): whose work the game is built on, and on what terms.
// The models first (their makers asked to be named), then the flight controllers and their
// configurators, the physics, the map and its data, and the libraries the page ships.

import { h } from "./h.ts";

interface Credit {
  what: string;
  /** Who made it, and where to find them. */
  by: string;
  link: string;
  /** The licence or permission it is used under. */
  terms: string;
}

const SECTIONS: readonly { title: string; credits: readonly Credit[] }[] = [
  {
    title: "Vehicles",
    credits: [
      {
        what: "The TBS Chupito: the airframe, its name and logos",
        by: "Team BlackSheep (TBS)",
        link: "https://www.team-blacksheep.com/",
        terms: "Chupito and the TBS logos are TBS's; used with their permission",
      },
      {
        what: "The Chupito's 3D model, and the wing's first flight model",
        by: "narenana's Nanawing simulator",
        link: "https://sim.narenana.com/",
        terms: "Used with TBS's permission",
      },
      {
        what: "FPV Drone (the 5\" quad's model)",
        by: "PinaPipe, on Sketchfab",
        link: "https://sketchfab.com/3d-models/fpv-drone-92152c31ec9a4a87b2a0478bd114d293",
        terms: "CC BY 4.0",
      },
      {
        what: "Military Truck",
        by: "Raphael Escamilla, on Sketchfab",
        link: "https://sketchfab.com/3d-models/military-truck-d3a85af5faef4fddb217b3fce073614c",
        terms: "CC BY 4.0",
      },
      {
        what: "The pilot and the rifle (Quantum Modular Character Free Sample)",
        by: "Fab",
        link: "https://www.fab.com/listings/8e200050-3158-4762-b297-f785b5b1533d",
        terms: "Fab Standard License",
      },
    ],
  },
  {
    title: "Flight controllers",
    credits: [
      {
        what: "Betaflight, and Betaflight Configurator",
        by: "The Betaflight project",
        link: "https://betaflight.com/",
        terms: "GPL-3.0",
      },
      {
        what: "Betaflight on a virtual clock, built for the browser",
        by: "cudaflight (Synetic Labs)",
        link: "https://github.com/Synetic-Labs/cudaflight",
        terms: "GPL-3.0",
      },
      {
        what: "INAV, and INAV Configurator",
        by: "The INAV project",
        link: "https://github.com/iNavFlight/inav",
        terms: "GPL-3.0",
      },
      {
        what: "ArduPilot (the game's own server)",
        by: "The ArduPilot project",
        link: "https://ardupilot.org/",
        terms: "GPL-3.0",
      },
    ],
  },
  {
    title: "Physics, map and data",
    credits: [
      {
        what: "SkyFlow-Dynamics (the quad's physics)",
        by: "Synetic Labs",
        link: "https://github.com/Synetic-Labs",
        terms: "",
      },
      {
        what: "CesiumJS (the globe)",
        by: "Cesium",
        link: "https://cesium.com/platform/cesiumjs/",
        terms: "Apache-2.0",
      },
      {
        what: "World Imagery and terrain",
        by: "Esri and its partners",
        link: "https://www.esri.com/",
        terms: "Esri's terms of use",
      },
      {
        what: "Photorealistic 3D Tiles (with your own key)",
        by: "Google",
        link: "https://developers.google.com/maps/documentation/tile/3d-tiles",
        terms: "Google Maps Platform terms",
      },
      {
        what: "Ground heights for places typed in",
        by: "Open-Meteo (Copernicus DEM)",
        link: "https://open-meteo.com/",
        terms: "CC BY 4.0",
      },
      {
        what: "Runways for the starting places",
        by: "OurAirports",
        link: "https://ourairports.com/",
        terms: "Public domain",
      },
    ],
  },
  {
    title: "Libraries",
    credits: [
      {
        what: "Rapier (collisions)",
        by: "Dimforge",
        link: "https://rapier.rs/",
        terms: "Apache-2.0",
      },
      {
        what: "Trystero (head to head over the internet)",
        by: "Dan Motzenbecker",
        link: "https://github.com/dmotz/trystero",
        terms: "MIT",
      },
      {
        what: "milsymbol (map symbols)",
        by: "Måns Beckman",
        link: "https://github.com/spatialillusions/milsymbol",
        terms: "MIT",
      },
      {
        what: "alien-signals",
        by: "Johnson Chu",
        link: "https://github.com/stackblitz/alien-signals",
        terms: "MIT",
      },
      {
        what: "Inter and JetBrains Mono (type)",
        by: "Rasmus Andersson; JetBrains",
        link: "https://fontsource.org/",
        terms: "OFL-1.1",
      },
    ],
  },
];

export function creditsTab(): HTMLElement {
  return h(
    "div",
    { class: "credits" },
    h("h4", null, "Credits"),
    ...SECTIONS.flatMap((s) => [
      h("h5", null, s.title),
      h(
        "table",
        { class: "keys-table" },
        h(
          "tbody",
          null,
          s.credits.map((c) =>
            h(
              "tr",
              null,
              h("td", null, c.what),
              h("td", null, h("a", { href: c.link, target: "_blank", rel: "noopener" }, c.by)),
              h("td", { class: "muted" }, c.terms),
            ),
          ),
        ),
      ),
    ]),
  );
}
