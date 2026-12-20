// The panel's refresh follows the camera's fields, on the host with a simulated panel: from any phase, with
// clocks that drift.
// Run: pnpm test (or tsx --test mods/analog/test/pace.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-pace-");

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "pace_test"), join(DIR, "pace_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the refresh follows the fields", () => {
  const r = spawnSync(join(BIN, "pace_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
