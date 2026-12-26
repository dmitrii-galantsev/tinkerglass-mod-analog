// Host test for the analog mod's Select Aircraft patch: a fake Embedded
// Wizard runtime behind read-only pages, as RELRO keeps them on the
// goggles, walked through the stock radio-group code path.
// Run: pnpm test (or tsx --test mods/analog/test/aircraft_switch.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-std=gnu11",
    "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "aircraft_switch_test"), join(DIR, "aircraft_switch_test.c"),
  ]);
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "build_gate_test"), join(DIR, "build_gate_test.c"), "-lpthread", "-ldl",
  ]);
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("build gate, the ANALOG row, the press, and every refusal", () => {
  const r = spawnSync(join(BIN, "aircraft_switch_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("on another firmware build the mod starts nothing", () => {
  const r = spawnSync(join(BIN, "build_gate_test"), { encoding: "utf8", timeout: 10_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
