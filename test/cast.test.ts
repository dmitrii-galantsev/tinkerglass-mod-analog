// view/cast.c on the host: Screen Cast's frame ring over run/analog/cast.sock (contract "cast").
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-cast-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-pthread", "-I", join(DIR, "../view"), "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "cast_test"), join(DIR, "cast_test.c"), join(DIR, "../view/cast.c"),
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the ring is handed over, a field arrives as NV12 at its pace, a removed name comes back, nothing leaks", () => {
  const r = spawnSync(join(BIN, "cast_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
