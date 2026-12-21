// The decoder's line and field flywheel (sync_flywheel) on a synthetic NTSC picture with known timing: after a fade into
// noise, a transmitter restart at another phase, a radio pause and the setting switched off and on, every line start is
// back on the camera's grid and every picture line in its row.
// Run: pnpm test (or tsx --test mods/analog/test/sync.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-sync-"));

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-o", join(BIN, "sync_test"), join(DIR, "sync_test.c"), "-lm"], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the flywheel keeps lines on the grid and in their rows over a fade, a restart, a pause, a switch and a start in noise", () => {
  const r = spawnSync(join(BIN, "sync_test"), { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
