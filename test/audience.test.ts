// The Audience child on the host: the tile set from a search's results, the scale to 320x240, the mosaic's rectangles,
// the status text, the ring a reader never sees torn, and the whole child (hops, stale tiles, the mosaic on cast.sock,
// pick, stop, a radio that gives nothing) against a pretended radio. Run: pnpm test (or tsx --test mods/analog/test/audience.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { readFileSync, rmSync } from "node:fs";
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
  // The pick path's steps carry one clock (CLOCK_MONOTONIC ms) so the service's and the child's lines can be lined up.
  const st = r.stderr ?? "";
  const pick = st.match(/audience: t=(\d+) picked R7 5880 MHz/);
  const end = st.match(/audience: t=(\d+) end$/m);
  const ended = st.match(/audience: t=(\d+) ended$/m);
  assert.ok(pick && end && ended, `stamped pick path lines missing:\n${st}`);
  assert.ok(Number(pick[1]) <= Number(end[1]) && Number(end[1]) <= Number(ended[1]), "pick path stamps go backwards");
});

test("audience.c takes the contract's values from the generated header, with no defaults of its own", () => {
  const src = readFileSync(join(DIR, "../view/audience.c"), "utf8");
  const gen = readFileSync(join(DIR, "../gen/tg_analog_contract.h"), "utf8");
  assert.doesNotMatch(src, /#\s*(?:ifndef|define)\s+TG_AUDIENCE_/, "a default that can differ from contract.json");
  const used = new Set(src.match(/\bTG_AUDIENCE_[A-Z_]+/g));
  for (const name of ["SOCKET", "STATUS", "MIN_HOP_MS", "DWELL_MS", "DWELL_SMOOTH_MS", "MOSAIC_FPS"])
    assert.ok(used.has(`TG_AUDIENCE_${name}`), `audience.c does not use TG_AUDIENCE_${name}`);
  for (const name of used) assert.match(gen, new RegExp(`#define ${name} `), `${name} is not generated`);
});
