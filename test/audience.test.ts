// The Audience child on the host: the tile set from a search's results, the scale to 320x240, the mosaic's rectangles,
// the status text, the ring a reader never sees torn, and the whole child (hops, stale tiles, the mosaic on cast.sock,
// pick, stop, a radio that gives nothing) against a pretended radio. Run: pnpm test (or tsx --test mods/analog/test/audience.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-audience-");

before(() => {
  const inc = ["-I", join(DIR, "../view"), "-I", join(DIR, "../../../device/sdk")];
  // the decoder's and cast.c's own warnings are not this test's
  for (const [src, out] of [["fm_cvbs_demod.c", "demod.o"], ["cast.c", "cast.o"]]) {
    execFileSync("cc", ["-O2", "-std=gnu11", "-pthread", "-DCVBS_OUT_YUV", ...inc, "-c", join(DIR, "../view", src), "-o", join(BIN, out)], { stdio: "inherit" });
  }
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-pthread", "-DCVBS_OUT_YUV", ...inc,
    "-o", join(BIN, "audience_test"), join(DIR, "audience_test.c"), join(BIN, "demod.o"), join(BIN, "cast.o"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("tiles, scale, mosaic, status, ring, hops, stale tiles, cast mosaic, pick, stop, a deaf radio", () => {
  const r = spawnSync(join(BIN, "audience_test"), { encoding: "utf8", timeout: 120_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
