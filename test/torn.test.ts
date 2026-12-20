// Which lines the analog decoder calls torn: a burst of noise, never a clean bright picture, NTSC and PAL, up to twice the
// usual deviation. Run: pnpm test (or tsx --test mods/analog/test/torn.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";
import { hostC, linuxC } from "../../../host/testing.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-torn-");

before(() => {
  execFileSync("cc", ["-O3", "-Wall", "-Wextra", "-std=gnu11", "-o", join(BIN, "torn_test"), join(DIR, "torn_test.c"), "-lm"], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("a burst tears lines, a bright picture does not", () => {
  const r = spawnSync(join(BIN, "torn_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
