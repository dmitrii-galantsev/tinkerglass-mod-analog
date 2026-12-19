// auto_rec is On when nobody wrote the key: entry.c reads it through the platform's cfg_get, which answers the schema's
// default for an unset key. This runs the real tgc_cfg_get over the schema the install writes from mod.json.
// Run: pnpm test (or tsx --test mods/analog/test/auto_rec_default.test.ts)
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { settingsText } from "../../../host/core/src/plan.ts";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const MOD = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const PLATFORM = resolve(MOD, "../..");
const TMP = tmpDir("tg-autorec-default-");

before(() => {
  const root = join(TMP, "root");
  mkdirSync(join(root, "vendor/tinkerglass/current"), { recursive: true });
  mkdirSync(join(root, "data/tinkerglass/config"), { recursive: true });
  const manifest = JSON.parse(readFileSync(join(MOD, "mod.json"), "utf8"));
  writeFileSync(join(root, "vendor/tinkerglass/current/settings"), settingsText([{ manifest, files: [] }]));
  writeFileSync(join(TMP, "get.c"), `#include <stdio.h>
#include "tgc.h"
int main(void) { char v[16]; int r = tgc_cfg_get("analog", "auto_rec", v, sizeof v); printf("%d %s", r, r > 0 ? v : ""); return 0; }
`);
  execFileSync("cc", ["-DTG_HOST", "-w", "-I", join(PLATFORM, "device/sdk"), "-I", join(PLATFORM, "device/runtime/common"),
    "-o", join(TMP, "get"), join(TMP, "get.c"), join(PLATFORM, "device/runtime/common/tgc.c"), "-lm"], { stdio: "inherit" });
});
after(() => rmSync(TMP, { recursive: true, force: true }));

const read = () => execFileSync(join(TMP, "get"), { env: { ...process.env, TG_ROOT: join(TMP, "root") }, encoding: "utf8" });

test("auto_rec reads 1 when the key was never written", () => assert.equal(read(), "1 1"));
test("and 0 when the pilot turned it off", () => {
  writeFileSync(join(TMP, "root/data/tinkerglass/config/analog.conf"), "auto_rec=0\n");
  assert.equal(read(), "1 0");
});
