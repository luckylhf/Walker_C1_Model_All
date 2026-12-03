import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'script'))
from build_models import validate_mjcf


class MjcfTest(unittest.TestCase):
    def test_delivered_models_match_urdf(self):
        stems = ('walker_c1', 'walker_c1_with_dummyhands', 'walker_c1_with_hands')
        for stem in stems:
            with self.subTest(stem=stem):
                robot = ET.parse(ROOT / 'urdf' / f'{stem}.urdf').getroot()
                validate_mjcf(mujoco, ROOT / 'mujoco' / f'{stem}.xml', robot)

    def test_rejects_dummy_hand_mjcf_drift(self):
        stem = 'walker_c1_with_dummyhands'
        source = ROOT / 'mujoco' / f'{stem}.xml'
        robot = ET.parse(ROOT / 'urdf' / f'{stem}.urdf').getroot()
        scene = ET.parse(source).getroot()
        mesh = scene.find(".//geom[@name='L_dummy_hand_link_collision_0']").attrib['mesh']
        changes = (
            ('.', 'model', 'walker_c1_with_hands', 'expected model name'),
            (f"asset/mesh[@name='{mesh}']", 'file', 'meshes/dummy_hand/L_dummy_hand_link.STL',
             'must reference mujoco/meshes_collision/dummy_hand'),
            ("actuator/motor[@name='L_hip_pitch_joint_motor']", 'ctrlrange', '-1 1',
             'control and force limits must match'),
            ("sensor/gyro[@name='body_imu_gyro']", 'site', 'head_imu_site',
             'must measure the .* frame'),
        )
        with tempfile.TemporaryDirectory() as directory:
            stage = Path(directory)
            path = stage / 'mujoco' / source.name
            path.parent.mkdir()
            (stage / 'meshes').symlink_to(ROOT / 'meshes', target_is_directory=True)
            (path.parent / 'meshes_collision').symlink_to(ROOT / 'mujoco/meshes_collision',
                                                         target_is_directory=True)
            for xpath, attr, value, message in changes:
                with self.subTest(attr=attr):
                    broken = ET.parse(source)
                    broken.find(xpath).set(attr, value)
                    broken.write(path, encoding='utf-8')
                    with self.assertRaisesRegex(ValueError, message):
                        validate_mjcf(mujoco, path, robot)


if __name__ == '__main__':
    unittest.main()
