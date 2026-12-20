// The film look: with it Off the decoded fields are main's bit for bit, and a change applies from the next field;
// Soft and Strong are an S curve that keeps black and white, a colour roll-off that keeps the hue, keep channels
// past white and black that the stock pack clips, and the NEON kernel gives the C kernel's bits (in qemu-aarch64);
// picture_calm gives the fields it gave before picture tuning went.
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
    "-O2", "-Wall", "-Wextra", "-std=gnu11", "-DCVBS_OUT_YUV",
    "-o", join(BIN, "film_test"), join(DIR, "film_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("film Off is main's picture; Soft and Strong: curve, hue, tone range", () => {
  const r = spawnSync(join(BIN, "film_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the film kernel is the same with NEON", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const bin = join(BIN, "film_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-DCVBS_OUT_YUV", "-o", bin, join(DIR, "film_test.c"), "-lm"], { stdio: "inherit" });
  const r = spawnSync("qemu-aarch64", [bin, "kernel"], { encoding: "utf8", timeout: 300000 });
  assert.equal(r.status, 0, `the C test failed under qemu:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
