// The analog settings file, that click_filter and temporal_filter really turn their filters off, and that a file
// with picture tuning's old keys reads quietly as one without them.
// Run: pnpm test (or tsx --test mods/analog/test/settings.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-settings-"));

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-DCVBS_NO_NEON",
    "-o", join(BIN, "settings_test"), join(DIR, "settings_test.c"), "-lm"], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("settings: defaults, parsing, and each filter switch", () => {
  const r = spawnSync(join(BIN, "settings_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
