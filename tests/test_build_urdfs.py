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
            'script/build_models.py', 'script/foot_collisions.py',
            'docs/source/body.urdf.xml', 'docs/source/left_hand.urdf.xml',
            'docs/source/right_hand.urdf.xml', 'docs/source/dummy_hands.urdf.xml',
            'config/hand_mounts.json',
        )
        robots = ('walker_c1', 'walker_c1_with_hands', 'walker_c1_with_dummyhands')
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


if __name__ == '__main__':
    unittest.main()
