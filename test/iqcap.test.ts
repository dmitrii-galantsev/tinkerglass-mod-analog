// IQ capture: frame sizes (IQ8_MRC4's prelude, markers without samples), the request line, and whole captures
// from a fake radio reader: replayable frames, metadata that agrees, losses counted, refusals.
// Run: pnpm test (or tsx --test mods/analog/test/iqcap.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-iqcap-");

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-I", join(DIR, "../view"), "-o", join(BIN, "iqcap_test"),
    join(DIR, "iqcap_test.c"), join(DIR, "../view/iqcap.c"), "-lpthread"], { stdio: "inherit" });
  mkdirSync(join(BIN, "iq"));
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("captures are whole frames as replay reads them, with honest metadata, and bad requests are refused", () => {
  const r = spawnSync(join(BIN, "iqcap_test"), [], { encoding: "utf8", timeout: 120000, env: { ...process.env, TMPDIR: BIN } });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
