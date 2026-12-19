// view/radio.c on the host against a pretended hook on a fake usbfs: radio_start keeps 64-frame requests; the new
// radio_start_chunks uses the frames asked, and radio_stop's wait is the requests it drains (two of them plus one frame).
// Run: pnpm test
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-radio-host-");
const ROOT = `/tmp/tgrh-${process.pid}`;   // radio.c's device path buffer is 64 bytes: keep the fake paths short

before(() => {
  const inc = join(BIN, "inc");
  mkdirSync(inc, { recursive: true });
  writeFileSync(join(inc, "tg_contract.h"), [
    `#define TEST_ROOT "${ROOT}"`,
    `#define TG_PATH_USB_SYSFS "${ROOT}/sys"`,
    `#define TG_PATH_USB_NODES "${ROOT}/dev"`,
    "",
  ].join("\n"));
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-pthread", "-I", inc, "-I", join(DIR, "../view"), "-I", join(DIR, "../../../device/sdk"),
    "-Wl,--wrap=ioctl,--wrap=poll",
    "-o", join(BIN, "radio_host_test"), join(DIR, "radio_host_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => { rmSync(BIN, { recursive: true, force: true }); rmSync(ROOT, { recursive: true, force: true }); });

test("radio_start keeps 64-frame requests; radio_start_chunks uses its frames and shortens stop", () => {
  const r = spawnSync(join(BIN, "radio_host_test"), { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the radio host test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
