import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import trimesh


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'script'))
from build_models import validate_mjcf


class MjcfTest(unittest.TestCase):
    def test_offline_feet_have_convex_hulls_and_use_capsules_in_mjcf(self):
        model = mujoco.MjModel.from_xml_path(str(ROOT / 'mujoco/walker_c1.xml'))
        for side in ('L', 'R'):
            link = f'{side}_ankle_roll_link'
            file = f'{link}.STL'
            with self.subTest(side=side):
                hull = trimesh.load(ROOT / 'meshes/foot_hulls' / file, force='mesh')
                source = trimesh.load(ROOT / 'meshes/body_v2' / file, force='mesh')
                self.assertTrue(hull.is_convex and hull.is_watertight)
                np.testing.assert_allclose(hull.bounds, source.bounds, rtol=0, atol=1e-8)
                on_foot = model.geom_bodyid == model.body(link).id
                collidable = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
                self.assertEqual(model.geom_type[on_foot & collidable].tolist(),
                                 [mujoco.mjtGeom.mjGEOM_CAPSULE] * 7)

    def test_delivered_models_match_urdf(self):
        stems = ('walker_c1', 'walker_c1_with_dummyhands', 'walker_c1_with_Uhands', 'walker_c1_with_dh116s')
        for stem in stems:
            with self.subTest(stem=stem):
                robot = ET.parse(ROOT / 'urdf' / f'{stem}.urdf').getroot()
                validate_mjcf(mujoco, ROOT / 'mujoco' / f'{stem}.xml', robot)

    def test_dh116s_actuator_and_mimic_counts(self):
        stem = 'walker_c1_with_dh116s'
        robot = ET.parse(ROOT / 'urdf' / f'{stem}.urdf').getroot()
        self.assertEqual((len(robot.findall('link')), len(robot.findall('joint'))), (76, 75))
        self.assertEqual(len(robot.findall('joint/mimic')), 10)
        for side in ('L', 'R'):
            self.assertEqual(
                robot.find(f"joint[@name='{side}_hand_mount_joint']/parent").get('link'),
                f'{side}_wrist_adapter_link',
            )
        compiled = mujoco.MjModel.from_xml_path(str(ROOT / 'mujoco' / f'{stem}.xml'))
        self.assertEqual((compiled.nu, compiled.neq), (43, 10))
        for side in ('L', 'R'):
            name = f'{side}_hand_finger12'
            limit = robot.find(f"joint[@name='{name}']/limit")
            self.assertEqual(tuple(float(limit.get(k)) for k in ('lower', 'upper')),
                             tuple(compiled.actuator(f'{name}_position').ctrlrange))

    def test_dh116s_urdf_import_uses_distinct_hand_meshes(self):
        robot = ET.parse(ROOT / 'urdf/walker_c1_with_dh116s.urdf').getroot()
        robot.find('mujoco/compiler').set('strippath', 'false')
        for mesh in robot.iter('mesh'):
            relative = mesh.get('filename').removeprefix('package://walker_c1_description/')
            mesh.set('filename', str(ROOT / relative))
        model = mujoco.MjModel.from_xml_string(ET.tostring(robot, encoding='unicode'))
        mesh_names = set()
        for link in robot.findall('link'):
            name = link.get('name')
            if not (name == 'base_link' or name.startswith(('L_hand_', 'R_hand_'))):
                continue
            visual = link.find('visual/geometry/mesh')
            if visual is None:
                continue
            expected = Path(visual.get('filename')).stem
            body = model.body(name)
            actual = {model.mesh(model.geom_dataid[i]).name for i in range(model.ngeom)
                      if model.geom_bodyid[i] == body.id and model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH}
            with self.subTest(link=name):
                self.assertEqual(actual, {expected})
                self.assertNotIn(expected, mesh_names)
            mesh_names.add(expected)
        self.assertEqual(len(mesh_names), 35)

    def test_rejects_dummy_hand_mjcf_drift(self):
        stem = 'walker_c1_with_dummyhands'
        source = ROOT / 'mujoco' / f'{stem}.xml'
        robot = ET.parse(ROOT / 'urdf' / f'{stem}.urdf').getroot()
        scene = ET.parse(source).getroot()
        mesh = scene.find(".//geom[@name='L_dummy_hand_link_collision_0']").attrib['mesh']
        changes = (
            ('.', 'model', 'walker_c1_with_Uhands', 'expected model name'),
            (f"asset/mesh[@name='{mesh}']", 'file', 'meshes/Dummy_Hand/L_dummy_hand_link.STL',
             'must reference mujoco/meshes_collision/Dummy_Hand'),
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
