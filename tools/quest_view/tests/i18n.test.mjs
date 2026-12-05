import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import {
  DEFAULT_LANG,
  DICT,
  getLang,
  graspAssetLabel,
  jointLabel,
  onLangChange,
  setLang,
  t,
  tabletopTaskLabel,
  toggleLang,
  translateBackendText,
  translateDemoStage,
} from "../i18n.mjs";
import { formatFingerLabels } from "../sharpa-force.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const toolsDir = path.resolve(__dirname, "..", "..");

test("default language is English and toggle switches EN <-> ZH with listener notifications", () => {
  assert.equal(DEFAULT_LANG, "en");
  assert.equal(getLang(), "en");

  const seen = [];
  const off = onLangChange((lang) => seen.push(lang));
  try {
    assert.equal(toggleLang(), "zh");
    assert.equal(getLang(), "zh");
    assert.equal(t("tab.local_grasp"), "固定腕部抓握");

    assert.equal(toggleLang(), "en");
    assert.equal(getLang(), "en");
    assert.equal(t("tab.local_grasp"), "Fixed-Wrist Grasp");
    assert.deepEqual(seen, ["zh", "en"]);
  } finally {
    off();
    setLang("en");
  }
});

test("DICT.en and DICT.zh have exact key parity and cover all HTML data-i18n attributes", () => {
  const enKeys = Object.keys(DICT.en).sort();
  const zhKeys = Object.keys(DICT.zh).sort();
  assert.deepEqual(enKeys, zhKeys);

  for (const htmlFile of ["ve33_wrist.html", "ve33_sharpa.html"]) {
    const html = fs.readFileSync(path.join(toolsDir, htmlFile), "utf8");
    const attrRe = /data-i18n(?:-(?:html|title|placeholder|aria))?="([^"]+)"/g;
    let m;
    while ((m = attrRe.exec(html)) !== null) {
      const key = m[1];
      assert.ok(key in DICT.en, `Missing EN key "${key}" referenced in ${htmlFile}`);
      assert.ok(key in DICT.zh, `Missing ZH key "${key}" referenced in ${htmlFile}`);
    }
    assert.ok(html.includes('id="lang-toggle"'), `Missing #lang-toggle in ${htmlFile}`);
    assert.ok(html.includes('data-lang-opt="en">EN<'), `Missing EN label in ${htmlFile}`);
    assert.ok(html.includes('data-lang-opt="zh">中<'), `Missing 中 label in ${htmlFile}`);
  }
});

test("domain catalogs, demo stages, backend status strings, and finger labels translate cleanly", () => {
  assert.equal(graspAssetLabel("official_sponge", "海绵", "en"), "Sponge");
  assert.equal(graspAssetLabel("official_sponge", "海绵", "zh"), "海绵");
  assert.equal(tabletopTaskLabel("shape_box", "形状配对板", "en"), "Shape Matching Board");
  assert.equal(tabletopTaskLabel("midi", "MIDI 电子琴", "en"), "MIDI Keyboard");
  assert.equal(tabletopTaskLabel("hammer_assembly", "装配锤子", "zh"), "装配锤子");

  assert.equal(jointLabel("index_mcp_abd", { lang: "en" }), "Index Abd");
  assert.equal(jointLabel("index_mcp_abd", { lang: "zh" }), "食指侧摆");

  assert.equal(translateDemoStage("2/4 四指依次对指 · 食指", "en"), "2/4 Sequential Pinch · Index");
  assert.equal(translateDemoStage("4/4 握拳", "zh"), "4/4 握拳");

  assert.equal(translateBackendText("在线", "en"), "Online");
  assert.equal(translateBackendText("报警 42", "en"), "Alarm 42");
  assert.equal(translateBackendText("固定腕部 · 自由空间", "en"), "Fixed Wrist · Free Space");
  assert.equal(
    translateBackendText("仿真反馈预览 · 真机出力关闭", "en"),
    "Sim feedback preview · Hardware torque off",
  );
  assert.equal(
    translateBackendText("虚实重合标定已保存！杆臂 (+12.0, -3.5, +4.0) mm", "en"),
    "AR overlap calibration saved! Lever (+12.0, -3.5, +4.0) mm",
  );

  assert.equal(formatFingerLabels(["thumb", "index", "pinky"], "en"), "Thumb, Index, Pinky");
  assert.equal(formatFingerLabels(["thumb", "index", "pinky"], "zh"), "拇指、食指、小指");
});
