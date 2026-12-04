import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class RebuildUrdfsTest(unittest.TestCase):
    def test_build_from_source_without_existing_urdfs(self):
        inputs = (
            'script/build_models.py', 'script/foot_collisions.py', 'script/dh116s.py',
            'docs/source/body_v2.urdf.xml',
            'docs/source/left_hand.urdf.xml',
            'docs/source/right_hand.urdf.xml', 'docs/source/dummy_hands.urdf.xml',
            'config/hand_mounts.json', 'config/dh116s.json', 'docs/source/dh116s_hands.urdf.xml',
        )
        robots = ('walker_c1', 'walker_c1_with_Uhands', 'walker_c1_with_dummyhands', 'walker_c1_with_dh116s')
        hands = ('ubt_left_hand_v3_lite', 'ubt_right_hand_v3_lite')
        with tempfile.TemporaryDirectory() as tmp:
            checkout = Path(tmp)
            for name in inputs:
                target = checkout / name
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(ROOT / name, target)
            subprocess.run(
                [sys.executable, '-E', '-B', '-S', 'script/build_models.py', '--urdf-only'],
                cwd=checkout, check=True,
            )
            for stem in robots + hands:
                with self.subTest(stem=stem):
                    output = Path('urdf') / f'{stem}.urdf'
                    self.assertEqual((checkout / output).read_bytes(), (ROOT / output).read_bytes())
                    if stem in robots:
                        compiler = ET.parse(checkout / output).getroot().find('mujoco/compiler')
                        self.assertIsNotNone(compiler)
                        self.assertEqual(compiler.get('fusestatic'), 'false')
                        self.assertEqual(float(compiler.attrib['boundmass']), 0.0)
                        self.assertNotIn('meshdir', compiler.attrib)


    def test_all_variants_use_the_same_v2_body(self):
        stems = ('walker_c1', 'walker_c1_with_dh116s', 'walker_c1_with_Uhands', 'walker_c1_with_dummyhands')
        base = ET.parse(ROOT / 'urdf/walker_c1.urdf').getroot()
        for stem in stems:
            with self.subTest(stem=stem):
                robot = ET.parse(ROOT / 'urdf' / f'{stem}.urdf').getroot()
                for tag in ('link', 'joint'):
                    actual = {node.get('name'): node for node in robot.findall(tag)}
                    for expected in base.findall(tag):
                        node = actual[expected.get('name')]
                        self.assertEqual(ET.tostring(node).strip(), ET.tostring(expected).strip())
                for side in ('L', 'R'):
                    wrist = robot.find(f"link[@name='{side}_wrist_roll_link']")
                    filename = f'package://walker_c1_description/meshes/body_v2/{side}_wrist_roll_link.STL'
                    for role in ('visual', 'collision'):
                        self.assertEqual(wrist.find(f'{role}/geometry/mesh').get('filename'), filename)
                    knee = robot.find(f"joint[@name='{side}_knee_pitch_joint']/limit")
                    self.assertEqual(tuple(float(knee.get(k)) for k in ('lower', 'upper')), (0, 2.583))
                    foot = robot.find(f"link[@name='{side}_ankle_roll_link']")
                    colliders = foot.findall('collision')
                    self.assertEqual(len(colliders), 7)
                    for collision in colliders:
                        z = float(collision.find('origin').get('xyz').split()[2])
                        radius = float(collision.find('geometry/cylinder').get('radius'))
                        self.assertAlmostEqual((z - radius) * 1000, -52)

    def test_dh116s_urdf_mimic_ranges_fit_the_followers(self):
        robot = ET.parse(ROOT / 'urdf/walker_c1_with_dh116s.urdf').getroot()
        joints = {joint.get('name'): joint for joint in robot.findall('joint')}
        for follower in joints.values():
            mimic = follower.find('mimic')
            if mimic is None:
                continue
            driver = joints[mimic.get('joint')]
            limit = follower.find('limit')
            for endpoint in ('lower', 'upper'):
                angle = float(driver.find('limit').get(endpoint))
                mapped = float(mimic.get('multiplier')) * angle + float(mimic.get('offset'))
                with self.subTest(follower=follower.get('name'), endpoint=endpoint):
                    self.assertLessEqual(float(limit.get('lower')), mapped)
                    self.assertLessEqual(mapped, float(limit.get('upper')))


if __name__ == '__main__':
    unittest.main()
