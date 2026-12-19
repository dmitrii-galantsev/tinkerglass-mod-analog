// Synthetic film look (fixed point): ramp levels and plateaus, chord against the curve's
// slope, film replacing contrast/brightness/gamma, chroma roll-off, film Off bit identity, NEON == C bits.
// Run: pnpm test (or tsx --test mods/analog/test/film.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-film-");

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11", "-DCVBS_NO_NEON", "-DCVBS_OUT_YUV", "-pthread",
    "-o", join(BIN, "film_test"), join(DIR, "film_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("synthetic film curve, chord and chroma roll-off", () => {
  const r = spawnSync(join(BIN, "film_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the film kernel is the same with NEON", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const bin = join(BIN, "film_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", [
    "-O3", "-std=gnu11", "-static", "-DCVBS_OUT_YUV", "-pthread", "-o", bin, join(DIR, "film_test.c"), "-lm",
  ], { stdio: "inherit" });
  const r = spawnSync("qemu-aarch64", [bin], { encoding: "utf8", timeout: 300000 });
  assert.equal(r.status, 0, `the C test failed under qemu:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
