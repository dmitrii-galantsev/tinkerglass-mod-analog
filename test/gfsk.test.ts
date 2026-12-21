// DJI's 2.4 GHz module on the host, with a pretended init: silent only once its agent is gone, and back with it.
// Run: pnpm test (or tsx --test mods/analog/test/gfsk.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { g3Contract } from "./host-contract.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-gfsk-");

before(() => {
  execFileSync("cc", [
    "-include", g3Contract(BIN),
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE",
    "-o", join(BIN, "gfsk_test"), join(DIR, "gfsk_test.c"),
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the 2.4 GHz module is silent without its agent and works again with it", () => {
  const r = spawnSync(join(BIN, "gfsk_test"), { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
