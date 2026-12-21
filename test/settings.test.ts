// The analog settings file, that click_filter and temporal_filter really turn their filters off, and that a file
// with picture tuning's old keys reads quietly as one without them.
// Run: pnpm test (or tsx --test mods/analog/test/settings.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, readFileSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { hostC, linuxC } from "../../../host/testing.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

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

// Exercise both display settings profiles without rewriting the generated header.
// Only the constants read by settings.c and picture.c are needed in this translation unit.
const contract = JSON.parse(readFileSync(join(DIR, "../contract.json"), "utf8"));
for (const platform of ["zv902", "zv300"]) {
  test(`settings: picture controls with ${platform} defaults`, () => {
    const exe = join(BIN, platform);
    const flags = {
      TG_TUNE_WIDE_DEFAULT: contract.tune.wide_default,
      TG_ANTS_DEFAULT: contract.ants.default,
      TG_ANTS_ALL: contract.ants.all,
      TG_CAPS_CP: contract.caps.cp[platform],
    };
    execFileSync("cc", [
      "-O2", "-std=gnu11", "-DCVBS_NO_NEON", "-DTG_ANALOG_CONTRACT_H",
      ...Object.entries(flags).map(([key, value]) => `-D${key}=${value}`),
      "-o", exe, join(DIR, "settings_test.c"), "-lm",
    ], { stdio: "inherit" });
    execFileSync(exe, { stdio: "inherit" });
  });
}
