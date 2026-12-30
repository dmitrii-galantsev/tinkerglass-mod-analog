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

test("the settings keep flat keys and gain section metadata and glyphs", () => {
  const manifest = JSON.parse(readFileSync(join(MOD, "mod.json"), "utf8"));
  const pictureGlyphs = { film: "film", picture_calm: "calm" };
  // "film" is in the host contract since 7cac515c, before the row glyphs above (1d868640), so every host
  // that accepts those accepts it; "hud" and "filter" came later (f647a739), hence the section glyphs below.
  const portableGlyphs = new Set(["picture", "film", "calm", "display", "settings"]);
  assert.equal(manifest.sections?.picture?.label, "Picture");
  assert.equal(manifest.sections?.picture?.glyph, "picture");
  assert.equal(manifest.sections?.picture?.summary, "Profile, sliders and calm");
  assert.deepEqual(manifest.config?.film?.options, ["Off", "Soft", "Strong", "Skyzone"]);
  assert.equal(manifest.sections?.picture?.hint, undefined, "nothing on the page is hidden");
  const sliders = ["brightness", "contrast", "saturation", "hue"];
  assert.deepEqual(Object.keys(manifest.config).filter((k) => manifest.config[k].section === "picture"),
    ["film", ...sliders, "picture_calm"]);
  for (const key of sliders) assert.ok(manifest.config[key].live, `${key} applies at once`);
  for (const [key, glyph] of Object.entries(pictureGlyphs)) {
    assert.ok(manifest.config?.[key], `${key} stays in the flat config`);
    assert.equal(manifest.config[key].section, "picture", key);
    assert.equal(manifest.config[key].glyph, glyph, key);
    assert.equal(manifest.config[key].when, undefined, `${key} is always shown`);
    assert.ok(portableGlyphs.has(glyph), `${key} uses a glyph older hosts know`);
  }
  for (const key of ["picture_tuning", "gamma"])
    assert.equal(manifest.config?.[key], undefined, `${key} is gone`);
  assert.equal(manifest.sections?.hud?.label, "Reception HUD");
  assert.equal(manifest.sections?.hud?.glyph, "display");
  for (const key of ["hud_side", "hud_vpos", "hud_size"])
    assert.equal(manifest.config?.[key]?.section, "hud", key);
  assert.equal(manifest.sections?.signal?.label, "Signal filters");
  assert.equal(manifest.sections?.signal?.glyph, "settings");
  assert.equal(manifest.sections?.signal?.count, true);
  for (const key of ["click_filter", "channel_filter", "cross_colour", "weak_recovery", "steady_black", "weak_picture",
    "sync_flywheel", "hold_lost_lines", "temporal_filter", "grain_filter", "search_on_open", "cp_offload"])
    assert.equal(manifest.config?.[key]?.section, "signal", key);
  for (const key of ["auto_rec", "bandwidth", "antennas", "picture_shape"])
    assert.equal(manifest.config?.[key]?.section, undefined, `${key} stays on the mod page`);
  assert.equal(manifest.config?.auto_rec?.default, true, "auto_rec is on by default");
});
