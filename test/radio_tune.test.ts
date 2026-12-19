// radio_tune on the host against a fake of the receive hook: no skipped tune on an unknown firmware, the hook's CUR_NF wait kept, no stale tuned
// word after a failed tune. Run: pnpm test (or tsx --test mods/analog/test/radio_tune.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-radio-tune-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-std=gnu11", "-pthread",
    "-I", join(DIR, "../view"), "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "radio_tune_test"), join(DIR, "radio_tune_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("radio_tune skips a tune only where the tuned word is known valid, forgets it on a failed tune, and keeps the hook's CUR_NF wait", () => {
  const r = spawnSync(join(BIN, "radio_tune_test"), { encoding: "utf8", timeout: 30_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
