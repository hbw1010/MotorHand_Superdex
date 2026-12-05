import test from "node:test";
import assert from "node:assert/strict";
import {
  MidiKeyTracker,
  midiKeyDisplayLabel,
  midiKeyToFrequency,
  parseMidiKeyName,
} from "../midi-synth.mjs";

test("parseMidiKeyName, frequencies, and display labels cover C3..C6 accurately", () => {
  assert.equal(parseMidiKeyName("c3"), 48);
  assert.equal(parseMidiKeyName("c4"), 60);
  assert.equal(parseMidiKeyName("a4"), 69);
  assert.equal(parseMidiKeyName("c_sharp4"), 61);
  assert.equal(parseMidiKeyName("c6"), 84);
  assert.equal(parseMidiKeyName("invalid"), null);

  assert.ok(Math.abs(midiKeyToFrequency("a4") - 440.0) < 1e-6);
  assert.ok(Math.abs(midiKeyToFrequency("c4") - 261.625565) < 1e-3);
  assert.equal(midiKeyDisplayLabel("c_sharp4"), "C#4");
  assert.equal(midiKeyDisplayLabel("f5"), "F5");
});

test("MidiKeyTracker applies hysteresis and sorts active polyphonic chord low-to-high", () => {
  const tracker = new MidiKeyTracker({ triggerOn: 0.24, releaseBelow: 0.1 });

  // Light touch below trigger threshold -> no noteOn
  let res = tracker.update({ c4: 0.15, e4: 0.2 });
  assert.deepEqual(res.noteOns, []);
  assert.deepEqual(res.noteOffs, []);
  assert.deepEqual(res.activeKeys, []);

  // Press G4 and C4 together -> triggers both, sorted C4 then G4
  res = tracker.update({ g4: 0.55, c4: 0.4 });
  assert.equal(res.noteOns.length, 2);
  assert.deepEqual(res.activeKeys, ["c4", "g4"]);

  // Slight bounce still above releaseBelow -> stays held without re-trigger
  res = tracker.update({ g4: 0.18, c4: 0.14 });
  assert.deepEqual(res.noteOns, []);
  assert.deepEqual(res.noteOffs, []);
  assert.deepEqual(res.activeKeys, ["c4", "g4"]);

  // Release G4 below releaseBelow -> noteOff only for G4
  res = tracker.update({ g4: 0.05, c4: 0.35 });
  assert.deepEqual(res.noteOns, []);
  assert.deepEqual(res.noteOffs, ["g4"]);
  assert.deepEqual(res.activeKeys, ["c4"]);

  // Reset clears held notes
  assert.deepEqual(tracker.reset(), ["c4"]);
});
