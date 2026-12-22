// The UI side of power saving (power_watch.c) on a clock of its own: Power save's IDLE asks the service for the park.
// Run: pnpm test (or tsx --test mods/analog/test/power_watch.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-power-watch-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-D_GNU_SOURCE",
    "-I", join(DIR, "../../../device/sdk"), "-I", join(DIR, "../gen"), "-I", join(DIR, ".."),
    "-o", join(BIN, "power_watch_test"), join(DIR, "power_watch_test.c"), "-lm", "-lpthread",
  ], { stdio: "inherit" });
  const so = (name: string, define: string, extra: string[]) =>
    execFileSync("cc", [
      "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-D_GNU_SOURCE", "-shared", "-fPIC", "-fvisibility=hidden",
      "-I", join(DIR, "../../../device/sdk"), "-I", join(DIR, "../gen"), "-I", join(DIR, ".."), `-D${define}`,
      "-o", join(BIN, name), join(DIR, "power_start_test.c"), ...extra,
    ], { stdio: "inherit" });
  so("other.so", "POWER_START_OTHER", []);
  so("mod.so", "POWER_START_MOD", ["-lm", "-lpthread"]);
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-o", join(BIN, "power_start_test"), join(DIR, "power_start_test.c"), "-ldl",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the setting is read at the start, though another module's tg_mod_changed comes first", () => {
  const r = spawnSync(join(BIN, "power_start_test"), [join(BIN, "other.so"), join(BIN, "mod.so")], { encoding: "utf8", timeout: 10_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("Power save asks the service for the park once the goggles are unused, and any use takes it back", () => {
  const r = spawnSync(join(BIN, "power_watch_test"), { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
