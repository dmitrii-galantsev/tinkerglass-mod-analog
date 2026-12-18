// The menu entries the C code starts by their place in mod.json ("analog.<n>"): a new entry before one of them makes
// a button open the wrong page.
// Run: pnpm test (or npx tsx --test mods/analog/test/menu_entries.test.ts)
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { test } from "node:test";
import { fileURLToPath } from "node:url";

const MOD = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const menu = JSON.parse(readFileSync(join(MOD, "mod.json"), "utf8")).menu as { run: string }[];

/** The entry a source file starts: the number in its first "analog.<n>" string. */
function entry(file: string): string | undefined {
  const n = readFileSync(join(MOD, file), "utf8").match(/"analog\.(\d+)/)?.[1];
  assert.ok(n, `${file} names no entry`);
  return menu[Number(n)]?.run;
}

test("joystick up opens the quick bar", () => assert.equal(entry("view/quickkey.c"), "quickbar"));
test("the quick bar and the Status menu's row open the channel list", () => {
  assert.equal(entry("quickbar.c"), "channels");
  assert.equal(entry("stock_ui.c"), "channels");
});

test("the picture controls keep flat settings and gain section metadata and glyphs", () => {
  const manifest = JSON.parse(readFileSync(join(MOD, "mod.json"), "utf8"));
  const glyphs = { picture_tuning: "picture", saturation: "saturation", contrast: "contrast",
    brightness: "brightness", gamma: "gamma", picture_calm: "calm" };
  assert.equal(manifest.sections?.picture?.label, "Picture tuning");
  assert.equal(manifest.sections?.picture?.glyph, "picture");
  for (const [key, glyph] of Object.entries(glyphs)) {
    assert.ok(manifest.config?.[key], `${key} stays in the flat config`);
    assert.equal(manifest.config[key].section, "picture", key);
    assert.equal(manifest.config[key].glyph, glyph, key);
  }
});
