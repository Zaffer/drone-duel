// INAV Configurator's Electron, in its page (DESIGN.md §6.6).
//
// INAV's configurator is an Electron app whose window is plain web code: it reaches Node and
// Electron only through `window.electronAPI`, which its preload (js/main/preload.js) defines
// and its main process (js/main/main.js, tcp.js, serial.js, udp.js) answers. This script goes
// into the configurator's page, before its own, and defines that API in the page instead:
//
// - its TCP link, to the simulator's address (net/target.ts's SIM_HOST) only, is a MessagePort
//   from the game's page, the frame's parent, carrying the flight controller's UART1 both ways
//   (as configurator-socket.ts's is for Betaflight's): Uint8Arrays, and "open" and "close";
// - serial ports, UDP, Bluetooth and its SITL's process are not there (empty lists, refusals);
// - its settings are in localStorage, under a prefix of their own;
// - a file it saves through its save dialog is downloaded; one it opens through its open
//   dialog is picked with the browser's file input; the rest (its backups) live in memory;
// - `?connect=tcp://simulator.invalid:5761` in the page's address connects it as it loads;
// - it does not ask GitHub for a newer configurator (its update_notify defaults to off), and
//   it finds the Electron version it logs as it starts (see below).
//
// After a reboot the configurator reconnects by itself, on its own clock (it drops the link
// 100 ms after it asks for the reboot and connects again 5 s later): nothing of the link's.
//
// It is the configurator's page's, not the game's: it imports nothing, and is built on its own.

const SIM_HOST = "simulator.invalid";
/** A parent that is not the game's page never answers: the link is refused after this, ms. */
const ANSWER_MS = 5000;
/** Between the flight controller's last bytes and its link's end, ms: as down a real socket,
 * the configurator reads what came before the end first. */
const LAST_WORDS_MS = 150;
/** The configurator's own version (its package.json): it checks the firmware's against it. */
const VERSION = "9.1.1";
/** Its settings' keys in localStorage, shared with the game's page (the same origin). */
const STORE = "inav-configurator:";
/** Its settings that differ from the app's defaults: no asking GitHub for a newer app. */
const DEFAULTS: Record<string, unknown> = { update_notify: false };
/** Where its files are, to it: a folder that is not on any disk. */
const HOME = "/inav-configurator";
const BACKUPS = `${HOME}/inav-backups`;
const DOWNLOADS = `${HOME}/downloads`;
const PICKED = `${HOME}/picked`;
/** A file it keeps appending to is downloaded once it has not grown for this long, ms. */
const APPENDED_MS = 2000;
/** Auto-connect: how often it looks for the configurator's port picker, how long it waits
 * between tries while the flight controller is not up, and for how long it tries, ms. */
const LOOK_MS = 250;
const RETRY_MS = 3000;
const GIVE_UP_MS = 60_000;

type Listener<T extends unknown[]> = (...args: T) => void;

/** One of the main process's events: `on` returns the handler that `off` takes. */
class Channel<T extends unknown[] = []> {
  private readonly handlers = new Set<Listener<T>>();
  on = (callback: Listener<T>): Listener<T> => {
    const handler: Listener<T> = (...args) => callback(...args);
    this.handlers.add(handler);
    return handler;
  };
  off = (handler: Listener<T>): void => {
    this.handlers.delete(handler);
  };
  emit(...args: T): void {
    for (const handler of [...this.handlers]) handler(...args);
  }
}

/** A line in the configurator's own log (as its GUI.log), and the console's. */
function say(message: string): void {
  console.warn(`[inav-configurator] ${message}`);
  const log = document.querySelector("div#log div.wrapper");
  if (!log) return;
  const line = document.createElement("p");
  const d = new Date();
  const two = (n: number): string => String(n).padStart(2, "0");
  const when = `${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())} @ ${two(d.getHours())}:${two(d.getMinutes())}:${two(d.getSeconds())}`;
  line.textContent = `${when} -- ${message}`;
  line.style.color = "#d9534f";
  log.append(line);
}

const basename = (path: string): string => path.split(/[\\/]/).pop() ?? path;

function bytes(data: unknown): Uint8Array<ArrayBuffer> {
  if (data instanceof ArrayBuffer) return new Uint8Array(data.slice(0));
  if (ArrayBuffer.isView(data)) {
    return new Uint8Array(data.buffer, data.byteOffset, data.byteLength).slice();
  }
  if (typeof data === "string") return new TextEncoder().encode(data);
  if (Array.isArray(data)) return Uint8Array.from(data as number[]);
  return new Uint8Array();
}

// --- The TCP link: the simulator's UART1 over the game's MessagePort -------------------------

type Connected = { error: false; id: number } | { error: true; errorMsg: string };
type Sent = { error: false; bytesWritten: number } | { error: true; msg: string };

interface Link {
  readonly port: MessagePort;
  open: boolean;
}

const tcpData = new Channel<[Uint8Array]>();
const tcpEnd = new Channel();
const tcpError = new Channel<[unknown]>();
let link: Link | null = null;
let links = 0;
/** Auto-connect's: since when the simulator's flight controller has not been up for the
 * configurator to connect to (performance.now(), ms), or null while it has been; and when
 * auto-connect may try again. */
let downSince: number | null = performance.now();
let nextTry = 0;

function tcpConnect(host: string, port: number): Promise<Connected> {
  tcpClose(); // One link at a time, as the app's main process keeps.
  if (host !== SIM_HOST) {
    const errorMsg = `tcp://${host}:${port}: in the browser, only the simulator's flight controller (${SIM_HOST}) is in reach`;
    say(errorMsg);
    return Promise.resolve({ error: true, errorMsg });
  }
  return new Promise((resolve) => {
    const channel = new MessageChannel();
    const self: Link = { port: channel.port1, open: false };
    link = self;
    const refuse = (why: string): void => {
      clearTimeout(unanswered);
      if (link === self) link = null;
      self.port.close();
      say(`tcp://${host}:${port}: ${why}`);
      downSince ??= performance.now();
      nextTry = performance.now() + RETRY_MS;
      resolve({ error: true, errorMsg: why });
    };
    const unanswered = setTimeout(() => refuse("the game did not hand over the link"), ANSWER_MS);
    self.port.onmessage = (e: MessageEvent<Uint8Array | "open" | "close">) => {
      const data = e.data;
      if (data === "open") {
        if (self.open || link !== self) return;
        clearTimeout(unanswered);
        self.open = true;
        downSince = null;
        resolve({ error: false, id: ++links });
      } else if (data === "close") {
        if (!self.open) return refuse("no flight controller is up");
        // It dropped the link (it reboots, or it is gone). Unless the configurator has moved
        // on to another link by then, it hears the end after what came before it.
        if (link === self) link = null;
        self.port.close();
        setTimeout(() => {
          if (link === null) tcpEnd.emit();
        }, LAST_WORDS_MS);
      } else if (self.open && link === self && data instanceof Uint8Array) {
        tcpData.emit(data);
      }
    };
    window.parent.postMessage({ duels: "configurator" }, window.location.origin, [channel.port2]);
  });
}

function tcpSend(data: unknown): Promise<Sent> {
  if (!link?.open) return Promise.resolve({ error: true, msg: "Socket closed or invalid" });
  const out = bytes(data);
  // Counted before it goes: handed over, it is empty here. Its queue sends the next message
  // only once this one's count is the whole of it (a short one holds it up for a second).
  const bytesWritten = out.byteLength;
  link.port.postMessage(out, [out.buffer]);
  return Promise.resolve({ error: false, bytesWritten });
}

function tcpClose(): void {
  if (!link) return;
  if (link.open) link.port.postMessage("close");
  link.port.close();
  link = null;
}

// --- Its settings, in localStorage -----------------------------------------------------------

/** `?connect=`'s address as the configurator's TCP port field has it ("host:port"), if any. */
function connectAddress(): string | null {
  const raw = new URLSearchParams(window.location.search).get("connect");
  if (!raw) return null;
  try {
    const url = new URL(raw.includes("://") ? raw : `tcp://${raw}`);
    return url.hostname ? `${url.hostname}:${url.port || "5761"}` : null;
  } catch {
    return null;
  }
}

const address = connectAddress();
/** With an address to connect to, the port picker is set to it as the configurator loads:
 * its last used port (port_handler.js) is TCP, and the TCP port's address is this one. */
const forced: Record<string, unknown> = address
  ? { last_used_port: "tcp", portOverride: address }
  : {};

function storeGet(key: string, defaultValue?: unknown): unknown {
  if (key in forced) return forced[key];
  let raw: string | null = null;
  try {
    raw = localStorage.getItem(STORE + key);
  } catch {}
  if (raw === null) return key in DEFAULTS ? DEFAULTS[key] : defaultValue;
  try {
    return JSON.parse(raw);
  } catch {
    return defaultValue;
  }
}

function storeSet(key: string, value: unknown): void {
  try {
    if (value === undefined) localStorage.removeItem(STORE + key);
    else localStorage.setItem(STORE + key, JSON.stringify(value));
  } catch {}
}

function storeDelete(key: string): void {
  try {
    localStorage.removeItem(STORE + key);
  } catch {}
}

// --- Files: downloads, the file picker, and the rest in memory -------------------------------

const files = new Map<string, BlobPart[]>();
const growing = new Map<string, ReturnType<typeof setTimeout>>();

function part(data: unknown): BlobPart {
  return typeof data === "string" ? data : bytes(data);
}

function download(path: string): void {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob(files.get(path) ?? []));
  a.download = basename(path);
  a.style.display = "none";
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 60_000);
}

interface FileFilter {
  name?: string;
  extensions?: string[];
}
interface DialogOptions {
  defaultPath?: string;
  filters?: FileFilter[];
  properties?: string[];
}

function showOpenDialog(options?: DialogOptions): Promise<{
  canceled: boolean;
  filePaths: string[];
}> {
  return new Promise((resolve) => {
    const input = document.createElement("input");
    input.type = "file";
    input.style.display = "none";
    input.multiple = options?.properties?.includes("multiSelections") ?? false;
    const extensions = (options?.filters ?? []).flatMap((f) => f.extensions ?? []);
    if (extensions.length && !extensions.includes("*")) {
      input.accept = extensions.map((e) => `.${e}`).join(",");
    }
    const done = (filePaths: string[]): void => {
      input.remove();
      resolve({ canceled: filePaths.length === 0, filePaths });
    };
    input.addEventListener("change", () => {
      done(
        [...(input.files ?? [])].map((file) => {
          const path = `${PICKED}/${file.name}`;
          files.set(path, [file]);
          return path;
        }),
      );
    });
    input.addEventListener("cancel", () => done([]));
    document.body.append(input);
    input.click();
  });
}

function showSaveDialog(options?: DialogOptions): Promise<{
  canceled: boolean;
  filePath: string;
}> {
  const name = basename(options?.defaultPath ?? "") || "inav-configurator.txt";
  return Promise.resolve({ canceled: false, filePath: `${DOWNLOADS}/${name}` });
}

function writeFile(filename: string, data: unknown): Promise<false> {
  files.set(filename, [part(data)]);
  if (filename.startsWith(`${DOWNLOADS}/`)) download(filename);
  return Promise.resolve(false);
}

function appendFile(filename: string, data: unknown): Promise<false> {
  const parts = files.get(filename) ?? [];
  parts.push(part(data));
  files.set(filename, parts);
  if (filename.startsWith(`${DOWNLOADS}/`)) {
    clearTimeout(growing.get(filename));
    growing.set(
      filename,
      setTimeout(() => {
        growing.delete(filename);
        download(filename);
      }, APPENDED_MS),
    );
  }
  return Promise.resolve(false);
}

async function readFile(
  filename: string,
  encoding: string | null = "utf8",
): Promise<{ error: false; data: string | Uint8Array } | { error: string }> {
  const parts = files.get(filename);
  if (!parts) return { error: `${filename}: no such file` };
  const blob = new Blob(parts);
  // As Node's readFile: no encoding, the bytes (Electron hands a Buffer over as these).
  if (encoding === null) return { error: false, data: new Uint8Array(await blob.arrayBuffer()) };
  return { error: false, data: await blob.text() };
}

function rm(path: string): Promise<false> {
  files.delete(path);
  return Promise.resolve(false);
}

function listBackups(): Promise<string[]> {
  return Promise.resolve(
    [...files.keys()]
      .filter((p) => p.startsWith(`${BACKUPS}/`) && /\.(txt|cli)$/.test(p))
      .map(basename),
  );
}

// --- What the browser has none of ------------------------------------------------------------

const serialData = new Channel<[Uint8Array]>();
const serialError = new Channel<[unknown]>();
const serialClose = new Channel();
const udpMessage = new Channel<[Uint8Array]>();
const udpError = new Channel<[unknown]>();
const childStdout = new Channel<[string]>();
const childStderr = new Channel<[string]>();
const childError = new Channel<[string]>();
const NO_SERIAL = "no serial ports in the browser: the configurator reaches the simulator over TCP";
const NO_UDP = "no UDP in the browser: the configurator reaches the simulator over TCP";

function serialConnect(path: string): Promise<{ error: true; msg: string }> {
  say(`${path}: ${NO_SERIAL}`);
  return Promise.resolve({ error: true, msg: NO_SERIAL });
}

function udpConnect(ip: string, port: number): Promise<{ error: true; errorMsg: string }> {
  say(`udp://${ip}:${port}: ${NO_UDP}`);
  return Promise.resolve({ error: true, errorMsg: NO_UDP });
}

function startChildProcess(command: string): void {
  setTimeout(() => childError.emit(`${command}: no SITL of the configurator's in the browser`));
}

const electronAPI = {
  listSerialDevices: (): Promise<string[]> => Promise.resolve([]),
  storeGet,
  storeSet,
  storeDelete,
  appGetPath: (name: string): string => `${HOME}/${name}`,
  appGetVersion: (): string => VERSION,
  appGetLocale: (): string => navigator.language,
  showOpenDialog,
  showSaveDialog,
  alertDialog: (message: unknown): number => {
    window.alert(String(message));
    return 0;
  },
  confirmDialog: (message: unknown): Promise<boolean> =>
    Promise.resolve(window.confirm(String(message))),
  tcpConnect,
  tcpClose,
  tcpSend,
  onTcpError: tcpError.on,
  offTcpError: tcpError.off,
  onTcpData: tcpData.on,
  offTcpData: tcpData.off,
  onTcpEnd: tcpEnd.on,
  offTcpEnd: tcpEnd.off,
  serialConnect,
  serialClose: (): Promise<{ error: false }> => Promise.resolve({ error: false }),
  serialSend: (): Promise<{ error: true; msg: string }> =>
    Promise.resolve({ error: true, msg: NO_SERIAL }),
  onSerialError: serialError.on,
  offSerialError: serialError.off,
  onSerialData: serialData.on,
  offSerialData: serialData.off,
  onSerialClose: serialClose.on,
  offSerialClose: serialClose.off,
  udpConnect,
  udpClose: (): Promise<{ error: false }> => Promise.resolve({ error: false }),
  udpSend: (): Promise<{ error: true; msg: string }> =>
    Promise.resolve({ error: true, msg: NO_UDP }),
  onUdpError: udpError.on,
  offUdpError: udpError.off,
  onUdpMessage: udpMessage.on,
  offUdpMessage: udpMessage.off,
  writeFile,
  appendFile,
  readFile,
  rm,
  chmod: (): Promise<false> => Promise.resolve(false),
  getBackupDir: (): Promise<string> => Promise.resolve(BACKUPS),
  openBackupDir: (): Promise<string> => Promise.resolve(BACKUPS),
  listBackups,
  startChildProcess,
  killChildProcess: (): void => {},
  onChildProcessStdout: childStdout.on,
  offChildProcessStdout: childStdout.off,
  onChildProcessStderr: childStderr.on,
  offChildProcessStderr: childStderr.off,
  onChildProcessError: childError.on,
  offChildProcessError: childError.off,
};

Object.defineProperty(window, "electronAPI", { value: Object.freeze(electronAPI) });

// As it starts it logs Electron's version from the user agent, and without one it stops there,
// before its tabs are wired: it is given the browser's own (Chrome's version) under that name.
if (!/Electron\/[\d.]+\d/.test(navigator.userAgent)) {
  const agent = navigator.userAgent;
  const chrome = /Chrome\/([\d.]+\d)/.exec(agent)?.[1] ?? "0.0";
  Object.defineProperty(navigator, "userAgent", { get: () => `${agent} Electron/${chrome}` });
}

// Its port picker looks for USB boards (DFU) every 250 ms and stops looking, port picker and
// all, where there is no WebUSB (an insecure page, another browser): none found, then.
if (!("usb" in navigator)) {
  Object.defineProperty(navigator, "usb", {
    value: {
      getDevices: () => Promise.resolve([]),
      addEventListener() {},
      removeEventListener() {},
    },
  });
}

// --- Auto-connect ----------------------------------------------------------------------------

// The port picker shows the address (`forced` above) once the configurator is up; then its
// connect button is pressed for the player, and pressed again every few seconds while the
// flight controller is not up: as the page loads, and when the configurator's own reconnect
// after a reboot (5 s after it, js/serial_backend.js's handleReconnect) finds it still down.
// Never after the player's own disconnect: that is no refusal. Never for long: a minute.
if (address) {
  setInterval(() => {
    if (downSince === null) return;
    const now = performance.now();
    if (now - downSince > GIVE_UP_MS) {
      downSince = null;
      return;
    }
    const picker = document.querySelector<HTMLSelectElement>("#port");
    const field = document.querySelector<HTMLInputElement>("#port-override");
    const button = document.querySelector<HTMLElement>("div.connect_controls a.connect");
    // The picker is disabled while connecting or connected.
    const idle = picker?.value === "tcp" && !picker.disabled && field?.value === address;
    if (!button || !idle || now < nextTry) return;
    nextTry = now + RETRY_MS;
    button.click();
  }, LOOK_MS);
}

// A module to the compiler (and to a test), a plain script once built.
export {};
