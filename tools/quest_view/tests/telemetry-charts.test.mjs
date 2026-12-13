import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import { DICT } from "../i18n.mjs";
import {
  FINGER_COLORS,
  FINGER_ORDER,
  MOTOR_KT_MNM_PER_A_12DOF,
  MOTOR_KT_MNM_PER_A_16DOF,
  NOMINAL_UNIT_TO_MNM,
  RAD_TO_DEG,
  TimeSeriesBuffer,
  VIEW_MODES,
  classifyJoint,
  computeYRange,
  extractSharpaFrame,
  extractWristFrame,
  mapWujiLoadsToGloveAxes,
} from "../telemetry-charts.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const toolsDir = path.resolve(__dirname, "..", "..");

test("all five fingers have distinct high-contrast colors", () => {
  const colors = FINGER_ORDER.map((f) => FINGER_COLORS[f]);
  assert.equal(colors.length, 5);
  assert.equal(new Set(colors).size, 5);
  for (const hex of colors) {
    assert.match(hex, /^#[0-9a-f]{6}$/i);
  }
});

test("classifyJoint distinguishes all 16 MotorHand joints and WujiHand2 naming accurately", () => {
  assert.deepEqual(classifyJoint("thumb_cmc_flex", 1), {
    finger: "thumb",
    role: "flex",
    key: "thumb_cmc_flex",
  });
  assert.deepEqual(classifyJoint("thumb_cmc_abd", 2), {
    finger: "thumb",
    role: "abd",
    key: "thumb_cmc_abd",
  });
  assert.deepEqual(classifyJoint("thumb_ip", 4), {
    finger: "thumb",
    role: "pip",
    key: "thumb_ip",
  });
  // Regression check: middle finger MCP flex must be 'flex', NOT 'pip'
  assert.deepEqual(classifyJoint("middle_mcp_flex", 7), {
    finger: "middle",
    role: "flex",
    key: "middle_mcp_flex",
  });
  assert.deepEqual(classifyJoint("middle_pip", 8), {
    finger: "middle",
    role: "pip",
    key: "middle_pip",
  });
  assert.deepEqual(classifyJoint("middle_mcp_abd", 14), {
    finger: "middle",
    role: "abd",
    key: "middle_mcp_abd",
  });
  assert.deepEqual(classifyJoint("r_index_finger_dip", 0), {
    finger: "index",
    role: "pip",
    key: "index_dip",
  });
  assert.deepEqual(classifyJoint("r_middle_finger_middle", 0), {
    finger: "middle",
    role: "pip",
    key: "middle_middle",
  });
  assert.deepEqual(classifyJoint("finger4_joint2", 0), {
    finger: "ring",
    role: "abd",
    key: "finger4_joint2",
  });
});

test("TimeSeriesBuffer maintains rolling window and resets cleanly on backwards clock jump", () => {
  const buf = new TimeSeriesBuffer(5000, 100);
  for (let t = 0; t <= 8000; t += 1000) {
    buf.push(t, { v: t });
  }
  const win3 = buf.window(3);
  assert.equal(win3.tEnd, 8000);
  assert.equal(win3.tStart, 5000);
  assert.ok(win3.items[0].tMs <= 5000);
  assert.equal(win3.items[win3.items.length - 1].v, 8000);

  // Backwards clock jump clears stale samples so lines never fold backwards
  buf.push(100, { v: 1 });
  assert.equal(buf.samples.length, 1);
  assert.equal(buf.samples[0].v, 1);
});

test("computeYRange returns clean bounds for empty, angle, and symmetric force series", () => {
  const emptyForce = computeYRange([], { minSpan: 40, symmetric: true });
  assert.equal(emptyForce.min, -20);
  assert.equal(emptyForce.max, 20);

  const forceRange = computeYRange(
    [{ values: [-12, 35, 62] }, { values: [0, -85, 10] }],
    { minSpan: 40, symmetric: true },
  );
  assert.equal(forceRange.min, -forceRange.max);
  assert.ok(forceRange.max >= 85);

  const angleRange = computeYRange(
    [{ values: [5, 42, 73] }],
    { minSpan: 30, symmetric: false, includeZero: true },
  );
  assert.equal(angleRange.min, 0);
  assert.ok(angleRange.max >= 73);
});

test("extractWristFrame aligns real hardware torque sign and 16-DOF/12-DOF scales with feedback curves", () => {
  const state16 = {
    active: true,
    dof: 16,
    hand_model: "16dof",
    axes: {
      "5": ["index_mcp_flex", 1, 1.0],
      "6": ["index_pip", -1, 1.0],
    },
    rows: [
      {
        id: 5,
        joint: "index_mcp_flex",
        input_rad: Math.PI / 4,
        sim_rad: Math.PI / 6,
        contact_motor_nm: -0.1593,
        mapped_contact_nm: -10.46,
        nominal_nm: -13.01,
        sent_motor_nm: -13.01,
        current_a: -1.309,
      },
      {
        id: 6,
        joint: "index_pip",
        input_rad: 0.5,
        sim_rad: 0.4,
        contact_motor_nm: -0.3016,
        mapped_contact_nm: -11.59,
        nominal_nm: -10.62,
        sent_motor_nm: 10.62,
        current_a: 0.96,
      },
    ],
  };
  const frame = extractWristFrame(state16);
  assert.equal(frame.realSource, "current");
  assert.equal(frame.ktMnmPerA, MOTOR_KT_MNM_PER_A_16DOF);
  assert.ok(Math.abs(frame.angleActual[0] - 45) < 1e-6);
  assert.ok(Math.abs(frame.angleSim[0] - 30) < 1e-6);
  // Simulation curve aligns on mapped_contact_nm * 10 (mN·m) and preserves raw contact_motor_nm
  assert.ok(Math.abs(frame.forceSim[0] - -104.6) < 1e-6);
  assert.ok(Math.abs(frame.rawContactNm[0] - -0.1593) < 1e-6);
  // Planned nominal: -13.01 MIT * 10 -> -130.1 mN·m
  assert.ok(Math.abs(frame.forcePlanned[0] - -13.01 * NOMINAL_UNIT_TO_MNM) < 1e-6);
  // 16-DOF real hardware response: -1.309 A * (+1) * 100 -> -130.9 mN·m (matches -130.1 mN·m!)
  assert.ok(Math.abs(frame.forceReal[0] - -1.309 * MOTOR_KT_MNM_PER_A_16DOF) < 1e-6);
  // Sign=-1 axis: +0.96 A * (-1) * 100 -> -96.0 mN·m (aligned with -106.2 mN·m)
  assert.ok(Math.abs(frame.forceReal[1] - -0.96 * MOTOR_KT_MNM_PER_A_16DOF) < 1e-6);

  // 12-DOF uses 50 mN·m/A and falls back to contact_motor_nm * 1000 when mapped_contact_nm is omitted
  const frame12 = extractWristFrame({
    active: true,
    dof: 12,
    hand_model: "12dof",
    axes: { "5": ["index_mcp_flex", -1, 1.0] },
    rows: [
      {
        id: 5,
        joint: "index_mcp_flex",
        input_rad: 0.5,
        sim_rad: 0.4,
        contact_motor_nm: 0.08,
        nominal_nm: 5.33,
        sent_motor_nm: -5.33,
        current_a: -1.07,
      },
    ],
  });
  assert.equal(frame12.ktMnmPerA, MOTOR_KT_MNM_PER_A_12DOF);
  assert.ok(Math.abs(frame12.forceSim[0] - 80) < 1e-6);
  assert.ok(Math.abs(frame12.forceReal[0] - 1.07 * MOTOR_KT_MNM_PER_A_12DOF) < 1e-6);

  // When hardware is inactive and no current/sent torque exists, real response stays 0 with realSource='off'
  const demoFrame = extractWristFrame({
    active: false,
    dof: 16,
    axes: { "5": ["index_mcp_flex", -1, 1.0] },
    rows: [
      {
        id: 5,
        joint: "index_mcp_flex",
        input_rad: 0.5,
        sim_rad: 0.4,
        contact_motor_nm: 0.05,
        mapped_contact_nm: 4.0,
        nominal_nm: 4.0,
        sent_motor_nm: null,
        current_a: null,
      },
    ],
  });
  assert.equal(demoFrame.realSource, "off");
  assert.equal(demoFrame.forceReal[0], 0);
  assert.ok(Math.abs(demoFrame.forceSim[0] - 40) < 1e-6);
});

test("extractSharpaFrame maps 20-DOF WujiHand2 loads onto 16-DOF MotorHand axes for Sim vs Real comparison", () => {
  const gloveJoints = ["thumb_cmc_flex", "index_mcp_flex", "index_pip", "index_mcp_abd"];
  const wujiNames = [
    "r_thumb_cmc_flex",
    "r_index_finger_mcp_flex",
    "r_index_finger_pip",
    "r_index_finger_dip",
    "r_index_finger_mcp_abd",
  ];
  const mapped = mapWujiLoadsToGloveAxes(
    gloveJoints,
    wujiNames,
    [0.04, 0.06, 0.02, -0.09, 0.01],
    "newton_metre",
  );
  assert.equal(mapped.unit, "mN·m");
  assert.deepEqual(mapped.mnm, [40, 60, -90, 10]); // DIP (-0.09) outweighs PIP (0.02) on coupled index_pip

  const sharpa = extractSharpaFrame(
    {
      frame: {
        simulated: true,
        load_unit: "newton_metre",
        glove_motor_rad: [0.2, 0.5, 0.4, 0.1],
        glove_driver_target_rad: [0.2, 0.35, 0.3, 0.1],
        glove_applied_nm: [1.0, 4.5, -3.2, 0.0],
        joint_names: wujiNames,
        position_rad: [0.2, 0.4, 0.3, 0.25, 0.1],
        hand_target_rad: [0.2, 0.5, 0.4, 0.3, 0.1],
        filtered_load_nm: [0.04, 0.06, 0.02, -0.09, 0.01],
      },
    },
    gloveJoints,
  );
  assert.equal(sharpa.gloveMeta.length, 4);
  assert.equal(sharpa.wujiMeta.length, 5);
  assert.ok(Math.abs(sharpa.gloveAngleActual[1] - 0.5 * RAD_TO_DEG) < 1e-6);
  assert.deepEqual(sharpa.forceSim, [40, 60, -90, 10]);
  assert.deepEqual(sharpa.forceReal, [10, 45, -32, 0]);
});

test("all 3 demos share unified #telemetry-view-select dropdown and complete chart i18n keys", () => {
  for (const htmlFile of ["ve33_wrist.html", "ve33_sharpa.html"]) {
    const html = fs.readFileSync(path.join(toolsDir, htmlFile), "utf8");
    assert.ok(html.includes('id="telemetry-view-select"'), `Missing dropdown in ${htmlFile}`);
    for (const mode of VIEW_MODES) {
      assert.ok(html.includes(`value="${mode}"`), `Missing mode "${mode}" in ${htmlFile}`);
    }
  }

  const src = fs.readFileSync(path.join(__dirname, "..", "telemetry-charts.mjs"), "utf8");
  const keyRe = /\bt\(\s*'([^']+)'/g;
  let m;
  while ((m = keyRe.exec(src)) !== null) {
    const key = m[1];
    assert.ok(key in DICT.en, `Missing EN i18n key "${key}" used in telemetry-charts.mjs`);
    assert.ok(key in DICT.zh, `Missing ZH i18n key "${key}" used in telemetry-charts.mjs`);
  }
});
