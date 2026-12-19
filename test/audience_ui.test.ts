// The audience grid app (audience_ui.c): its decisions in C (layout, colour, selection, torn tiles, control lines), and the
// whole app on the host against tools/audience_fake, a stand-in for the child that serves audience.sock as the contract says.
// Run: pnpm test (or tsx --test mods/analog/test/audience_ui.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawn, spawnSync, type ChildProcess } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";
import { linuxC } from "../../../host/testing.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const MOD = resolve(DIR, "..");
const REPO = resolve(DIR, "../../..");
const CONTRACT = JSON.parse(readFileSync(join(REPO, "contract/device.json"), "utf8"));
const { analog_dir: DATA, log: LOG, run: RUN } = CONTRACT.paths;
const POPUP_DIR = dirname(CONTRACT.files.popup as string);
const TMP = tmpDir("tg-aud-ui-");
const UNIT = join(TMP, "audience_ui_test");
const APP = join(TMP, "audience_ui");
const FAKE = join(TMP, "audience_fake");

const INC = ["-I", join(REPO, "device/sdk"), "-I", join(REPO, "device/runtime/common"), "-I", join(REPO, "device/lib/ui")];
const UI_SRC = [join(REPO, "device/lib/ui/ui.c"), join(REPO, "device/lib/ui/draw.c"), join(REPO, "device/runtime/common/tgc.c")];

before(() => {
  const cc = (out: string, src: string, extra: string[]) => execFileSync("cc", [
    "-DTG_HOST", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-format-truncation", "-std=gnu11", ...INC,
    "-o", out, src, ...extra,
  ], { stdio: "inherit" });
  cc(UNIT, join(MOD, "test/audience_ui_test.c"), [...UI_SRC, "-lm", "-lpthread"]);
  cc(APP, join(MOD, "audience_ui.c"), [...UI_SRC, "-lm", "-lpthread"]);
  execFileSync("cc", ["-O1", "-Wall", "-Wextra", "-std=gnu11", "-o", FAKE, join(MOD, "tools/audience_fake.c")], { stdio: "inherit" });
});
after(() => rmSync(TMP, { recursive: true, force: true }));

test("the app reads the ring through the child's own header, not a copy of its structs", () => {
  const src = readFileSync(join(MOD, "audience_ui.c"), "utf8");
  assert.match(src, /#include "view\/audtile\.h"/);
  assert.doesNotMatch(src, /\}\s*aud_(?:hdr|slot)_t\s*;/, "a copy of the contract's structs");
  assert.doesNotMatch(src, /#define\s+AUD_(?:MAGIC|W|H)\b/, "a copy of the contract's sizes");
});

test("layout, colour, selection, torn tiles and control lines", () => {
  const r = spawnSync(UNIT, { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

// ---- the app against the fake ----

const sleep = (ms: number) => new Promise((f) => setTimeout(f, ms));

function root(conf = "mode=1\n"): string {
  const r = mkdtempSync(join(TMP, "r-"));
  mkdirSync(join(r, DATA), { recursive: true });
  mkdirSync(join(r, RUN, "analog"), { recursive: true });
  mkdirSync(join(r, LOG), { recursive: true });
  mkdirSync(join(r, RUN, POPUP_DIR), { recursive: true });
  if (conf) writeFileSync(join(r, DATA, "analog.conf"), conf);
  return r;
}
const sock = (r: string) => join(r, RUN, "analog/audience.sock");
const read = (p: string) => (existsSync(p) ? readFileSync(p, "utf8") : "");
const cmd = (r: string) => read(join(r, DATA, "analog.cmd"));
const log = (r: string) => read(join(r, LOG, "tinkerglass.log"));

async function fake(r: string, args: string[] = []): Promise<ChildProcess> {
  const p = spawn(FAKE, [sock(r), "--log", join(r, "fake.log"), ...args], { stdio: "inherit" });
  for (let i = 0; i < 100 && !existsSync(sock(r)); i++) await sleep(20);
  assert.ok(existsSync(sock(r)), "the fake did not listen");
  return p;
}

function app(r: string, env: Record<string, string> = {}): { p: ChildProcess; key: (k: string) => void; exit: Promise<number | null> } {
  const p = spawn(APP, [], {
    env: { ...process.env, TG_ROOT: r, TG_UI_KEYS: "-", TG_UI_FONTS: join(REPO, "device/lib/ui/font"), ...env },
    stdio: ["pipe", "ignore", "inherit"],
  });
  return { p, key: (k) => p.stdin!.write(`${k}\n`), exit: new Promise((f) => p.on("exit", f)) };
}

const lines = (s: string) => s.split("\n").filter(Boolean);

test("the joystick moves the selection and OK picks it: the lines are the contract's", async () => {
  const r = root();
  const f = await fake(r);
  const a = app(r, { TG_UI_CHECK_RECTS: "1" });
  try {
    await sleep(1200);
    for (const k of ["RIGHT", "DOWN", "LEFT", "OK"]) { a.key(k); await sleep(150); }
    assert.equal(await a.exit, 0);
    assert.deepEqual(lines(read(join(r, "fake.log"))), ["sel 1", "sel 3", "sel 2", "pick 2"]);
    assert.equal(cmd(r), "audience start\n", "pick is the child's to act on: the app appends no mode line");
    assert.equal(read(join(r, DATA, "analog.conf")), "mode=1\n");
  } finally { a.p.kill(); f.kill(); }
});

test("BACK sends stop and closes", async () => {
  const r = root();
  const f = await fake(r);
  const a = app(r);
  try {
    await sleep(1200);
    a.key("BACK");
    assert.equal(await a.exit, 0);
    assert.deepEqual(lines(read(join(r, "fake.log"))), ["stop"]);
    assert.equal(cmd(r), "audience start\n");
  } finally { a.p.kill(); f.kill(); }
});

test("a socket that closes ends the app with a message", async () => {
  const r = root();
  const f = await fake(r, ["--exit-after-ms", "900"]);
  const a = app(r);
  try {
    assert.equal(await a.exit, 0);
    assert.match(log(r), /audience\[\d+\] Audience ended/);
    assert.equal(cmd(r), "audience start\naudience stop\n", "a dead child may have been restarted by the service: stop it");
  } finally { a.p.kill(); f.kill(); }
});

test("no socket for the whole wait: No radio, and the service is told to stop", async () => {
  const r = root();
  const a = app(r, { TG_AUDIENCE_WAIT_MS: "600" });
  try {
    assert.equal(await a.exit, 0);
    assert.match(log(r), /audience\[\d+\] No radio/);
    assert.equal(cmd(r), "audience start\naudience stop\n");
  } finally { a.p.kill(); }
});

test("a child that writes no tile: No radio, and stop goes over the socket", async () => {
  const r = root();
  const f = await fake(r, ["--silent"]);
  const a = app(r, { TG_AUDIENCE_WAIT_MS: "600" });
  try {
    assert.equal(await a.exit, 0);
    assert.match(log(r), /audience\[\d+\] No radio/);
    assert.deepEqual(lines(read(join(r, "fake.log"))), ["stop"]);
    assert.equal(cmd(r), "audience start\n");
  } finally { a.p.kill(); f.kill(); }
});

/** The popup card the app publishes to core.display (device/sdk/tg_popup.h): a header of 10 words, then BGRA pixels. */
async function popupCard(r: string, minDrawn = 0): Promise<{ x: number; y: number; w: number; h: number; drawn: number } | undefined> {   // drawn: pixels that are not the card's own colour
  const path = join(r, RUN, CONTRACT.files.popup as string);
  for (let i = 0; i < 100; i++, await sleep(20)) {
    if (!existsSync(path)) continue;
    const b = readFileSync(path);
    if (b.length < 40 || b.readUInt32LE(0) !== 0x32504754 || b.readUInt32LE(4) === 0 || b.readUInt32LE(4) % 2) continue;
    const count = new Map<number, number>();
    for (let o = 40; o + 3 < b.length; o += 4) count.set(b.readUInt32LE(o), (count.get(b.readUInt32LE(o)) ?? 0) + 1);
    const pixels = (b.length - 40) / 4;
    const card = { x: b.readInt32LE(8), y: b.readInt32LE(12), w: b.readInt32LE(16), h: b.readInt32LE(20), drawn: pixels - Math.max(...count.values()) };
    if (card.drawn >= minDrawn) return card;
  }
  return undefined;
}

// The grid is an opaque full-screen overlay drawn by core.display, not a full-screen tg_ui app on VIDEO0: the
// analog picture holds the plane and its display memory, and a full-screen open retried while it winds down fails
// after the first try (tg_ui leaves the process's ion0 open). The overlay file is the proof; TG_UI_CHECK_RECTS
// makes the toolkit abort if a push declares boxes that miss a pixel the app changed.
test("the grid is a full-screen overlay and pushes only its changed tiles", async () => {
  const r = root();
  const f = await fake(r);
  const a = app(r, { TG_UI_CHECK_RECTS: "1" });
  try {
    await sleep(1200);
    const card = await popupCard(r, 5000);
    assert.ok(card, "the app published no grid overlay to core.display");
    assert.deepEqual([card.x, card.y, card.w, card.h], [0, 0, 1920, 1080]);
    assert.ok(card.drawn > 5000, `the overlay has no grid drawn on it (${card.drawn} px)`);
    a.key("BACK");
    assert.equal(await a.exit, 0);
    assert.deepEqual(lines(read(join(r, "fake.log"))), ["stop"]);
  } finally { a.p.kill(); f.kill(); }
});

// Opened as the console's row opens it (core.menu, TG_LAUNCHED_BY=menu): the refusal is a card on the picture, not a
// silent exit, and nothing reaches analog.cmd.
for (const [name, setup, why, says] of [
  ["an O4 aircraft is armed", (r: string) => writeFileSync(join(r, DATA, "flying"), ""), /refused: Not while flying/,
    /audience\[\d+\] Not while flying: An O4 aircraft is armed\./],
  ["analog is off", () => {}, /refused: Analog is off/, /audience\[\d+\] Analog is off: Select ANALOG in Select Aircraft first\./],
] as const) {
  test(`nothing starts while ${name}, and the card says so`, async () => {
    const r = root(name === "analog is off" ? "mode=0\n" : "mode=1\n");
    setup(r);
    const a = app(r, { TG_LAUNCHED_BY: "menu" });
    try {
      const card = await popupCard(r);
      assert.ok(card, "no card was published");
      assert.ok(card.w > 0 && card.h > 0 && card.drawn > 500, `the card has no text on it (${card.drawn} px)`);
      a.key("BACK");
      assert.equal(await a.exit, 0);
      assert.equal(cmd(r), "");
      assert.match(log(r), why);
      assert.match(log(r), says, "the card says what to do");
    } finally { a.p.kill(); }
  });
}
