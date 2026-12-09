// The configurator's link to the flight controller, in the web version (DESIGN.md §6.6, §18).
//
// Betaflight's configurator reaches a SITL over a WebSocket of raw bytes. The web version has
// no server to open one to: its flight controller is in a worker of the game's page. This
// script goes into the configurator's page, before its own (drone_duels.webdata puts it
// there), and stands in for a WebSocket to the simulator's address (net/target.ts's
// SIM_HOST): it asks the game's page, the frame's parent, for the flight controller's port
// and is handed a MessagePort to the worker (sim/worker.ts's Plugging), which carries the
// serial port's bytes both ways. Any other address gets a real WebSocket.
//
// It is the configurator's page's, not the game's: it imports nothing, and is built on its
// own (scripts/build.ts); it is not the simulator's either (sim/ has no page).

const SIM_HOST = "simulator.invalid";
/** A parent that is not the game's page never answers: the link is refused after this, ms. */
const ANSWER_MS = 5000;
/** Between the flight controller's last bytes and its link closing, ms. */
const LAST_WORDS_MS = 150;
const [CONNECTING, OPEN, CLOSING, CLOSED] = [0, 1, 2, 3] as const;

type Handler<E> = ((event: E) => void) | null;

/** As much of a WebSocket as carries bytes: what the configurator's transport uses, and what
 * a caller may reasonably look at. */
class SerialSocket extends EventTarget {
  static readonly CONNECTING = CONNECTING;
  static readonly OPEN = OPEN;
  static readonly CLOSING = CLOSING;
  static readonly CLOSED = CLOSED;
  readonly CONNECTING = CONNECTING;
  readonly OPEN = OPEN;
  readonly CLOSING = CLOSING;
  readonly CLOSED = CLOSED;

  readonly extensions = "";
  readonly bufferedAmount = 0;
  binaryType: BinaryType = "blob";
  readyState: number = CONNECTING;
  onopen: Handler<Event> = null;
  onmessage: Handler<MessageEvent> = null;
  onclose: Handler<CloseEvent> = null;
  onerror: Handler<Event> = null;

  private readonly port: MessagePort;
  private readonly unanswered: ReturnType<typeof setTimeout>;

  constructor(
    readonly url: string,
    readonly protocol: string,
  ) {
    super();
    const channel = new MessageChannel();
    this.port = channel.port1;
    this.port.onmessage = (e: MessageEvent<Uint8Array | "open" | "close">) => this.take(e.data);
    this.unanswered = setTimeout(() => this.end(1006), ANSWER_MS);
    window.parent.postMessage({ duels: "configurator" }, window.location.origin, [channel.port2]);
  }

  private take(data: Uint8Array | "open" | "close"): void {
    if (data === "open") {
      if (this.readyState !== CONNECTING) return;
      clearTimeout(this.unanswered);
      this.readyState = OPEN;
      this.fire("open", new Event("open"));
    } else if (data === "close") {
      // No flight controller up: try again later.
      if (this.readyState === CONNECTING) this.end(1013);
      // Or it dropped the link (it reboots). Its last words came just before ("Rebooting",
      // the configurator's cue to connect again), and the configurator reads each message
      // a moment after it arrives: the close comes after them, as down a real socket.
      else setTimeout(() => this.end(1000), LAST_WORDS_MS);
    } else if (this.readyState === OPEN) {
      const bytes = data.slice();
      const as = this.binaryType === "arraybuffer" ? bytes.buffer : new Blob([bytes]);
      this.fire("message", new MessageEvent("message", { data: as }));
    }
  }

  send(data: ArrayBuffer | ArrayBufferView | Blob | string): void {
    if (this.readyState === CONNECTING) {
      throw new DOMException("still connecting", "InvalidStateError");
    }
    if (this.readyState !== OPEN) return;
    if (typeof data === "string") this.port.postMessage(new TextEncoder().encode(data));
    else if (data instanceof Blob) {
      void data.arrayBuffer().then((b) => this.port.postMessage(new Uint8Array(b)));
    } else if (ArrayBuffer.isView(data)) {
      this.port.postMessage(new Uint8Array(data.buffer, data.byteOffset, data.byteLength).slice());
    } else this.port.postMessage(new Uint8Array(data).slice());
  }

  close(code = 1000): void {
    if (this.readyState === CLOSED) return;
    this.port.postMessage("close");
    this.end(code);
  }

  private end(code: number): void {
    if (this.readyState === CLOSED) return;
    clearTimeout(this.unanswered);
    this.readyState = CLOSED;
    this.port.close();
    // After the caller's own turn, as a socket's close comes.
    setTimeout(() => {
      if (code !== 1000) this.fire("error", new Event("error"));
      this.fire("close", new CloseEvent("close", { code, wasClean: code === 1000 }));
    });
  }

  private fire(type: "open" | "message" | "close" | "error", event: Event): void {
    this.dispatchEvent(event);
    (this[`on${type}`] as Handler<Event>)?.(event);
  }
}

const isSimulator = (url: string | URL): boolean => {
  try {
    return new URL(String(url)).hostname === SIM_HOST;
  } catch {
    return false;
  }
};

window.WebSocket = new Proxy(window.WebSocket, {
  construct(real, [url, protocols]: [string | URL, (string | string[])?]) {
    if (!isSimulator(url)) return new real(url, protocols);
    const protocol = Array.isArray(protocols) ? (protocols[0] ?? "") : (protocols ?? "");
    return new SerialSocket(String(url), protocol);
  },
});

// A module to the compiler (and to its test), a plain script once built.
export {};
