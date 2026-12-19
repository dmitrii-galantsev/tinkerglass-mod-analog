// The Audience child's cost against a paced pretended radio (test/audience_bench.c): visits/s, ms a visit, CPU.
// A short window here; run the binary with a longer one for numbers to quote. Run: pnpm test
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-audience-bench-");

before(() => {
  const inc = ["-I", join(DIR, "../view"), "-I", join(DIR, "../../../device/sdk")];
  for (const [src, out] of [["fm_cvbs_demod.c", "demod.o"], ["cast.c", "cast.o"]]) {
    execFileSync("cc", ["-O2", "-std=gnu11", "-pthread", "-DCVBS_OUT_YUV", ...inc, "-c", join(DIR, "../view", src), "-o", join(BIN, out)], { stdio: "inherit" });
  }
  execFileSync("cc", [
    "-O2", "-std=gnu11", "-pthread", "-DCVBS_OUT_YUV", ...inc,
    "-o", join(BIN, "audience_bench"), join(DIR, "audience_bench.c"), join(BIN, "demod.o"), join(BIN, "cast.o"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("noise and a live channel against the paced radio report visits/s and CPU", () => {
  const r = spawnSync(join(BIN, "audience_bench"), ["noise8", "live2_6", "1200"], { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the benchmark failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  const lines = r.stdout.split("\n").filter((l) => /^(noise8|live2_6)\s/.test(l));
  assert.equal(lines.length, 2, `expected two scenario lines:\n${r.stdout}`);
  for (const l of lines) assert.match(l, /tiles\/s, .*ms\/visit, CPU/);
});
