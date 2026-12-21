// The idle detector (idle.c) on synthetic head, proximity, key and signal traces, at the goggles' 100 Hz and 250 ms tick.
// Run: pnpm test (or tsx --test mods/analog/test/idle.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-idle-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=c11",
    "-o", join(BIN, "idle_test"), join(DIR, "idle_test.c"), join(DIR, "../idle.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("a pilot's view is kept; a desk steps down, and DEEP only after a whole WARN that any use cancels", () => {
  const r = spawnSync(join(BIN, "idle_test"), { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
