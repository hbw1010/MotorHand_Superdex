"""Sharpa 右手轨迹单测。只读本地关节模型，不接入驱动。"""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sharpa_demo import export_sharpa_demo_jsonl, sharpa_demo_stage_for_position


class SharpaDemoMotionTest(unittest.TestCase):
    def test_right_hand_smooth_loop(self):
        model = Path(__file__).resolve().parents[2] / 'sharpa_teleop/assets/sharpa-hand/right.xml'
        joints = ET.parse(model).findall('.//worldbody//joint')
        with tempfile.TemporaryDirectory() as folder:
            path = export_sharpa_demo_jsonl(Path(folder) / 'right.jsonl')
            header, *frames = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertEqual((header['schema_version'],header['robot'],header['hand']), (2,'sharpa','right'))
        self.assertEqual(header['joint_names'], [j.attrib['name'] for j in joints])
        self.assertEqual(len(frames), 2001)
        self.assertEqual(frames[0]['target_rad'], [0.]*22)
        self.assertEqual(frames[-1]['target_rad'], frames[0]['target_rad'])
        limits = [tuple(map(float, j.get('range').split())) for j in joints]
        for i,f in enumerate(frames):
            self.assertEqual(f['t_ns'], i * 10_000_000)
            self.assertEqual(f['position_rad'], f['target_rad'])
            self.assertEqual(len(f['target_rad']), 22)
            for j,angle in enumerate(f['target_rad']):
                lo,hi=limits[j]
                self.assertTrue(math.isfinite(angle) and min(lo+.035,0) <= angle <= max(hi-.035,0))
                if j in (1,3):
                    self.assertLessEqual(abs(angle), math.radians(15))
                if i:
                    self.assertLessEqual(abs(angle-frames[i-1]['target_rad'][j]), .020)
        for start,end in [(110,190),(1420,1720)]:
            self.assertTrue(all(f['target_rad']==frames[start]['target_rad'] for f in frames[start:end+1]))
        # 四指依次主导屈伸，握持段保持足够的多指闭合。
        for k,j in enumerate((5,9,13,18)):
            q=frames[390+180*k]['target_rad']
            self.assertGreater(q[j],.35)
            self.assertTrue(all(q[n]<.2 for n in (5,9,13,18) if n!=j))
            self.assertGreater(frames[1500]['target_rad'][j], .6)

    def test_labels_and_no_wrong_hand(self):
        for t,idx in ((0,1),(3,2),(10.2,3),(14.2,4),(20,1),(25,2)):
            stage,label=sharpa_demo_stage_for_position(t)
            self.assertEqual(stage,idx)
            self.assertTrue(label.startswith(f'{idx}/4 '))
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'test.jsonl'
            for opts in ({'hand':'left'}, {'rate_hz':0}, {'rate_hz':-50}):
                with self.assertRaises(ValueError):
                    export_sharpa_demo_jsonl(p,**opts)
            self.assertFalse(p.exists())
