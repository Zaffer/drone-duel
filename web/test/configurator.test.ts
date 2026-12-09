// The configurator's frame (ui/configurator.ts): where it is told to connect (net/target.ts).

import { expect, test } from "bun:test";
import { configuratorAddress } from "../src/net/target.ts";

test("the configurator connects to the server's bridge, on the page's own origin", () => {
  expect(configuratorAddress("http://localhost:8600/")).toBe("ws://localhost:8600/ws/configurator");
  expect(configuratorAddress("http://127.0.0.1:8601/index.html")).toBe(
    "ws://127.0.0.1:8601/ws/configurator",
  );
  expect(configuratorAddress("https://example.org/")).toBe("wss://example.org/ws/configurator");
});
