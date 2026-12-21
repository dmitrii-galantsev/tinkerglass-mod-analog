// "No video signal": gone when a picture's lines arrive, also where its transmitter measures as noisy, and back for noise
// or a bare carrier.
// Run: pnpm test (or tsx --test mods/analog/test/video.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-video-");

before(() => {
  execFileSync("cc", [
    "-O3", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "video_test"), join(DIR, "video_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the notice goes when a picture's lines arrive", () => {
  const r = spawnSync(join(BIN, "video_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
