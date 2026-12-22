// Power saving, its C tests: the idle detector (idle.c) on synthetic traces at the goggles' 100 Hz and 250 ms tick, the
// warning's beeps and DDR (warn.h, view/ddr.c), the UI side (power_watch.c) on a clock of its own, and the power-off.
// Run: pnpm test (or tsx --test mods/analog/test/power.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-power-");
const GNU = ["-std=gnu11", "-D_GNU_SOURCE"];
const SDK = [...GNU, "-I", join(DIR, "../../../device/sdk"), "-I", join(DIR, "../gen"), "-I", join(DIR, "..")];
const SO = [...SDK, "-shared", "-fPIC", "-fvisibility=hidden"];

const cc = (out: string, source: string, flags: string[], libs: string[]) =>
  execFileSync("cc", ["-O1", "-Wall", "-Wextra", "-Werror", ...flags, "-o", join(BIN, out), join(DIR, source), ...libs], { stdio: "inherit" });

function passes(program: string, timeout: number, args: string[] = []) {
  const r = spawnSync(join(BIN, program), args, { encoding: "utf8", timeout });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
}

before(() => {
  cc("idle_test", "idle_test.c", ["-std=c11"], [join(DIR, "../idle.c"), "-lm"]);
  cc("power_test", "power_test.c", GNU, ["-lm"]);
  cc("power_off_test", "power_off_test.c", SDK, ["-ldl"]);
  cc("power_watch_test", "power_watch_test.c", SDK, ["-lm", "-lpthread", "-ldl"]);
  cc("other.so", "power_start_test.c", [...SO, "-DPOWER_START_OTHER"], []);
  cc("mod.so", "power_start_test.c", [...SO, "-DPOWER_START_MOD"], ["-lm", "-lpthread", "-ldl"]);
  cc("power_start_test", "power_start_test.c", ["-std=gnu11"], ["-ldl"]);
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("a pilot's view is kept; a desk steps down, and DEEP only after a whole WARN that any use cancels", () => {
  passes("idle_test", 60_000);
});

test("beep times, and DDR goes back", () => {
  passes("power_test", 60_000);
});

test("the settings are read at the start, though another module's tg_mod_changed comes first", () => {
  passes("power_start_test", 10_000, [join(BIN, "other.so"), join(BIN, "mod.so")]);
});

test("the settings drive the park and the power-off, which comes only after a whole, heard warning", () => {
  passes("power_watch_test", 60_000);
});

test("the power-off asks dji_glasses' own sysmode client for level 6, and without that client nothing", () => {
  passes("power_off_test", 10_000);
});
