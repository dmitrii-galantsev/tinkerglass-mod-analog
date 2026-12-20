// capture.c on the host: one branch in another process' memory changed and put back, and what is left alone.
// Run: pnpm test (or tsx --test mods/analog/test/capture.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { contractOf } from "./host-contract.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-capture-");

const PLATFORMS = ["zv902", "zv300"] as const;
before(() => {
  for (const p of PLATFORMS) execFileSync("cc", [
    "-include", contractOf(BIN, p),
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-I", join(DIR, "../gen"),
    "-o", join(BIN, `capture_test_${p}`), join(DIR, "capture_test.c"),
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

for (const p of PLATFORMS) test(`${p}: the capture's rate: set, given back, and only in code we know`, () => {
  const r = spawnSync(join(BIN, `capture_test_${p}`), [BIN], { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
