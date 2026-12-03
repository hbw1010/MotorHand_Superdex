import test from "node:test";
import assert from "node:assert/strict";
import {
  activeFingersForSide,
  classifySceneBody,
  forceEmissiveHex,
  formatFingerLabels,
  resolveBodyForceIntensity,
} from "../sharpa-force.mjs";

test("classifySceneBody maps MotorHand 16-DOF & 12-DOF links and excludes base_link", () => {
  assert.equal(classifySceneBody("glove_base_link"), null);
  assert.deepEqual(classifySceneBody("glove_thumb_cmc_flex_link"), {
    side: "glove",
    finger: "thumb",
    joint: "thumb_cmc_flex",
  });
  assert.deepEqual(classifySceneBody("glove_thumb_cmc_abd_link"), {
    side: "glove",
    finger: "thumb",
    joint: "thumb_cmc_abd",
  });
  assert.deepEqual(classifySceneBody("glove_thumb_mcp_connecting_rod_3"), {
    side: "glove",
    finger: "thumb",
    joint: "thumb_mcp",
  });
  assert.deepEqual(classifySceneBody("glove_thumb_ip_link"), {
    side: "glove",
    finger: "thumb",
    joint: "thumb_ip",
  });
  assert.deepEqual(classifySceneBody("glove_index_mount_link"), {
    side: "glove",
    finger: "index",
    joint: "index_mcp_abd",
  });
  assert.deepEqual(classifySceneBody("glove_pinky_mcp_abd_connecting_rod_2"), {
    side: "glove",
    finger: "pinky",
    joint: "pinky_mcp_abd",
  });
  assert.deepEqual(classifySceneBody("glove_middle_mcp_drive_link"), {
    side: "glove",
    finger: "middle",
    joint: "middle_mcp_flex",
  });
  assert.deepEqual(classifySceneBody("glove_ring_pip_dip_drive_link"), {
    side: "glove",
    finger: "ring",
    joint: "ring_pip",
  });
  assert.deepEqual(classifySceneBody("glove_ring_dip_link"), {
    side: "glove",
    finger: "ring",
    joint: "ring_dip",
  });
});

test("classifySceneBody maps WujiHand2 R/L finger bodies and excludes palm/wrist covers", () => {
  for (const palmBody of [
    "wuji_r_mount",
    "wuji_r_wrist",
    "wuji_r_midpalm_cover",
    "wuji_r_thenar_cover",
    "wuji_r_adductor_pollicis_cover",
    "wuji_r_index_palm_cover",
    "wuji_r_palm_middle_cover",
    "wuji_l_wrist",
  ]) {
    assert.equal(classifySceneBody(palmBody), null, `${palmBody} should not highlight`);
  }

  assert.deepEqual(classifySceneBody("wuji_r_thumb_proximal"), {
    side: "wuji",
    finger: "thumb",
    joint: "thumb_cmc_flex",
  });
  assert.deepEqual(classifySceneBody("wuji_r_thumb_proximal_abd"), {
    side: "wuji",
    finger: "thumb",
    joint: "thumb_cmc_abd",
  });
  assert.deepEqual(classifySceneBody("wuji_r_thumb_middle_cover"), {
    side: "wuji",
    finger: "thumb",
    joint: "thumb_mcp",
  });
  assert.deepEqual(classifySceneBody("wuji_l_thumb_tip_sensor_frame"), {
    side: "wuji",
    finger: "thumb",
    joint: "thumb_ip",
  });
  assert.deepEqual(classifySceneBody("wuji_r_index_finger_proximal_abd_cover"), {
    side: "wuji",
    finger: "index",
    joint: "index_mcp_abd",
  });
  assert.deepEqual(classifySceneBody("wuji_r_index_finger_proximal"), {
    side: "wuji",
    finger: "index",
    joint: "index_mcp_flex",
  });
  assert.deepEqual(classifySceneBody("wuji_l_middle_finger_middle"), {
    side: "wuji",
    finger: "middle",
    joint: "middle_pip",
  });
  assert.deepEqual(classifySceneBody("wuji_r_pinky_distal"), {
    side: "wuji",
    finger: "pinky",
    joint: "pinky_dip",
  });
});

test("resolveBodyForceIntensity differentiates loaded joints, sibling finger context, idle links, and legacy payloads", () => {
  const idle = { contact_fingers: [], wuji_joint_forces: {}, glove_joint_forces: {} };
  assert.equal(resolveBodyForceIntensity("glove_index_pip_link", idle), 0);
  assert.equal(resolveBodyForceIntensity("wuji_r_index_finger_middle", idle), 0);

  const jointFrame = {
    contact_fingers: ["index"],
    wuji_joint_forces: { index_dip: 0.85 },
    glove_joint_forces: { index_dip: 0.85, index_pip: 0.72 },
  };
  assert.equal(resolveBodyForceIntensity("glove_index_dip_link", jointFrame), 0.85);
  assert.equal(resolveBodyForceIntensity("glove_index_pip_link", jointFrame), 0.72);
  // Same contacting finger, non-primary joint gets subtle context tint
  assert.equal(resolveBodyForceIntensity("glove_index_mcp_link", jointFrame), 0.18);
  // Unrelated finger and palm stay 0
  assert.equal(resolveBodyForceIntensity("glove_middle_pip_link", jointFrame), 0);
  assert.equal(resolveBodyForceIntensity("glove_base_link", jointFrame), 0);
  // Wuji side matches symmetrically
  assert.equal(resolveBodyForceIntensity("wuji_r_index_finger_distal", jointFrame), 0.85);
  assert.equal(resolveBodyForceIntensity("wuji_r_index_finger_middle", jointFrame), 0.18);
  assert.equal(resolveBodyForceIntensity("wuji_r_index_palm_cover", jointFrame), 0);

  // Legacy payload without per-joint maps falls back to classic Wuji highlight intensity on both sides
  const legacy = { contact_fingers: ["thumb"] };
  assert.equal(resolveBodyForceIntensity("glove_thumb_mcp_link", legacy), 0.38);
  assert.equal(resolveBodyForceIntensity("wuji_r_thumb_middle", legacy), 0.38);
  assert.equal(resolveBodyForceIntensity("glove_index_mcp_link", legacy), 0);
});

test("forceEmissiveHex and finger HUD formatting match expected palette and ordering", () => {
  assert.equal(forceEmissiveHex(0), null);
  assert.equal(forceEmissiveHex(-0.1), null);
  assert.equal(forceEmissiveHex(0.18), 0x522205);
  assert.equal(forceEmissiveHex(0.38), 0x883a08);
  assert.equal(forceEmissiveHex(0.72), 0xcc4c08);
  assert.equal(forceEmissiveHex(1.0), 0xf23206);

  const fingers = activeFingersForSide("glove", {
    contact_fingers: ["pinky"],
    glove_joint_forces: { thumb_ip: 0.6, index_pip: 0.8 },
  });
  assert.deepEqual(fingers, ["thumb", "index", "pinky"]);
  assert.equal(formatFingerLabels(fingers), "拇指、食指、小指");
});
