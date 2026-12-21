// The panel's timing at a picture's start, on the host with a pretended display, for both goggles.
// Run: pnpm test (or tsx --test mods/analog/test/screen.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";
import { contractOf } from "./host-contract.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-screen-");
const PLATFORMS = ["zv902", "zv300"] as const;

before(() => {
  for (const p of PLATFORMS) execFileSync("cc", [
    "-include", contractOf(BIN, p), "-D_GNU_SOURCE",
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, p), join(DIR, "screen_test.c"), "-ldl", "-lm", "-lpthread",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

for (const p of PLATFORMS) test(`${p}: a picture begins with DJI's timing, whatever was left`, () => {
  const r = spawnSync(join(BIN, p), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
