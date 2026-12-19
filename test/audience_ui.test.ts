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
  const a = app(r);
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
    assert.equal(cmd(r), "audience start\n", "the child is gone: nothing to stop");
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

test("nothing starts while an O4 aircraft is armed or analog is off", async () => {
  const flying = root();
  writeFileSync(join(flying, DATA, "flying"), "");
  const a = app(flying);
  a.key("BACK");
  assert.equal(await a.exit, 0);
  assert.equal(cmd(flying), "");
  assert.match(log(flying), /refused: Not while flying/);

  const off = root("mode=0\n");
  const b = app(off);
  b.key("BACK");
  assert.equal(await b.exit, 0);
  assert.equal(cmd(off), "");
  assert.match(log(off), /refused: Analog is off/);
});
