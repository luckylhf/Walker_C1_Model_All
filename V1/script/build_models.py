#!/usr/bin/env python3
"""Build the C1 URDFs and MJCFs from source snapshots."""
import argparse
import copy
import csv
import itertools
import json
import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from foot_collisions import apply_foot_collisions, is_capsule_core

ROOT = Path(__file__).resolve().parents[1]
PKG = 'walker_c1_description'
GROUPS = {'walker_astron_description': 'body',
          'ubt_left_hand_v3_lite_description': 'left_hand',
          'ubt_right_hand_v3_lite_description': 'right_hand'}
IMU_LINKS = ('body_imu', 'head_imu')


def fmt(values):
    return ' '.join(f'{float(x):.16g}' for x in values)


def vec(node, key, default='0 0 0'):
    import numpy as np

    return np.fromstring(node.get(key, default) if node is not None else default, sep=' ')


def pose(node):
    import numpy as np
    from scipy.spatial.transform import Rotation

    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', vec(node, 'rpy')).as_matrix()
    t[:3, 3] = vec(node, 'xyz')
    return t


def quat(matrix):
    from scipy.spatial.transform import Rotation

    q = Rotation.from_matrix(matrix).as_quat()
    return fmt([q[3], *q[:3]])


def write_xml(root, path):
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def validate_compiled_inertials(mujoco, model, expected):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from model_inertials import check_body_coverage

    names = [model.body(i).name for i in range(1, model.nbody)]
    check_body_coverage(expected, names, 'Compiled MuJoCo model')
    mass_error = inertia_error = 0.0
    for name, (mass, com, tensor) in expected.items():
        body = model.body(name)
        rotation = Rotation.from_quat([*body.iquat[1:], body.iquat[0]]).as_matrix()
        realized = (rotation * body.inertia) @ rotation.T
        for label, actual, source, atol in (
            ('mass', body.mass.item(), mass, 1e-12),
            ('center of mass', body.ipos, com, 1e-12),
            ('inertia tensor', realized, tensor, 1e-12 + 1e-6 * np.abs(tensor).max()),
        ):
            if not np.allclose(actual, source, atol=atol, rtol=0):
                raise ValueError(f'{name!r}: compiled {label} {actual} differs from URDF {source}')
        mass_error = max(mass_error, abs(body.mass.item() - mass))
        inertia_error = max(inertia_error, float(np.max(np.abs(realized - tensor))))
    actual_mass = mujoco.mj_getTotalmass(model)
    source_mass = math.fsum(mass for mass, _, _ in expected.values())
    if not math.isclose(actual_mass, source_mass, abs_tol=1e-10, rel_tol=1e-12):
        raise ValueError(f'Compiled total mass {actual_mass:.12g} kg differs from URDF {source_mass:.12g} kg')
    return {
        'total_mass_kg': actual_mass,
        'full_inertia_max_abs_error_kg_m2': inertia_error,
        'source_mass_max_abs_error_kg': mass_error,
    }


def snapshot(group):
    r = ET.parse(ROOT / 'docs/source' / f'{group}.urdf.xml').getroot()
    for mesh in r.findall('.//mesh'):
        old = mesh.get('filename')
        pkg, rest = old.removeprefix('package://').split('/', 1)
        mesh.set('filename', f'package://{PKG}/meshes/{GROUPS[pkg]}/{Path(rest).name}')
    return r


def mesh_path(uri, package_root=None):
    prefix = f'package://{PKG}/'
    if not uri.startswith(prefix):
        raise ValueError(uri)
    return (ROOT if package_root is None else package_root) / uri[len(prefix):]


def collision_mesh_file(uri):
    source = mesh_path(uri).relative_to(ROOT / 'meshes')
    return Path('mujoco/meshes_collision') / source


def apply_wrist_visuals(r):
    """With-hands visual override only; retain original collision and inertia."""
    for side in ['L', 'R']:
        mesh = r.find(f"link[@name='{side}_wrist_roll_link']/visual/geometry/mesh")
        mesh.set('filename', f'package://{PKG}/meshes/visual/{side}_wrist_roll_no_flange.STL')


def apply_display_colors(r):
    """White body with requested dark-gray links and hands; preserve source snapshots."""
    gray = {'waist_yaw_link', 'waist_pitch_link'}
    gray.update(f'{side}_{part}_link' for side in ['L', 'R'] for part in
                ['shoulder_pitch', 'wrist_pitch', 'hip_pitch', 'ankle_roll'])
    for group in ['left_hand', 'right_hand']:
        gray.update(link.get('name') for link in
                    ET.parse(ROOT / 'docs/source' / f'{group}.urdf.xml').getroot().findall('link'))
    for link in r.findall('link'):
        for visual in link.findall('visual'):
            material = visual.find('material')
            if material is None:
                material = ET.SubElement(visual, 'material', name='walker_c1_white')
            color = material.find('color')
            if color is None:
                color = ET.SubElement(material, 'color')
            color.set('rgba', '0.2 0.2 0.2 1' if link.get('name') in gray else '1 1 1 1')


def apply_scene_visuals(r):
    """Dex-GMR scenery baked into C1 XML; keep C1 contact and robot parameters."""
    asset = r.find('asset')
    ET.SubElement(asset, 'texture', name='c1_scene_checker', type='2d', builtin='checker',
                  mark='cross', rgb1='0.2 0.3 0.4', rgb2='0.1 0.15 0.2',
                  markrgb='0.8 0.8 0.8', width='512', height='512')
    ET.SubElement(asset, 'texture', name='c1_scene_sky', type='skybox', builtin='gradient',
                  rgb1='0.38 0.51 0.63', rgb2='0.78 0.84 0.88', width='512', height='512')
    ET.SubElement(asset, 'material', name='c1_scene_floor', texture='c1_scene_checker',
                  texuniform='true', texrepeat='1 1', rgba='1 1 1 1',
                  specular='0.5', shininess='0.5', reflectance='0')
    world = r.find('worldbody')
    for light in world.findall('light'):
        world.remove(light)
    ET.SubElement(world, 'light', name='c1_fill_light', directional='true',
                  diffuse='0.4 0.4 0.4', specular='0.1 0.1 0.1',
                  pos='0 0 5', dir='0 0 -1', castshadow='false')
    ET.SubElement(world, 'light', name='c1_key_light', directional='true',
                  diffuse='0.6 0.6 0.6', specular='0.2 0.2 0.2',
                  pos='0 0 4', dir='0 0 -1', castshadow='true')
    floor = world.find("geom[@name='floor']")
    floor.set('material', 'c1_scene_floor')
    floor.set('rgba', '1 1 1 1')
    # Plane collision is infinite; zero XY size only extends its visual rendering.
    floor.set('size', '0 0 0.1')


def prepare_wrist_visuals(output_root):
    """Hide flange at z <= -38.5 mm; clip crossing faces without closing the cut."""
    import numpy as np
    import trimesh

    target = output_root / 'meshes/visual'
    target.mkdir(exist_ok=True)
    report = {}
    for side in ['L', 'R']:
        source = ROOT / 'meshes/body' / f'{side}_wrist_roll_link.STL'
        mesh = trimesh.load(source, force='mesh')
        cut = -.0385
        triangles = []
        for tri in mesh.triangles:
            # Remove the original flange top face, including STL roundoff.
            if tri[:, 2].max() <= cut + 1e-7:
                continue
            polygon = []
            for a, b in zip(tri, np.roll(tri, -1, axis=0)):
                inside_a, inside_b = a[2] >= cut, b[2] >= cut
                if inside_a:
                    polygon.append(a)
                if inside_a != inside_b:
                    intersection = a + (b - a) * ((cut - a[2]) / (b[2] - a[2]))
                    intersection[2] = cut
                    polygon.append(intersection)
            for i in range(1, len(polygon) - 1):
                triangles.append([polygon[0], polygon[i], polygon[i + 1]])
        vertices = np.asarray(triangles).reshape(-1, 3)
        clipped = trimesh.Trimesh(vertices=vertices, faces=np.arange(len(vertices)).reshape(-1, 3), process=True)
        clipped.update_faces(clipped.nondegenerate_faces())
        clipped.update_faces(clipped.triangles[:, :, 2].max(axis=1) > cut + 1e-7)
        clipped.remove_unreferenced_vertices()
        assert len(clipped.faces) > 0 and clipped.vertices[:, 2].min() >= -.0385 - 1e-7
        clipped.export(target / f'{side}_wrist_roll_no_flange.STL')
        report[side] = {'source_faces': len(mesh.faces), 'visual_faces': len(clipped.faces),
                        'cut_z_m': -.0385, 'cap': False, 'scope': 'with-hands visual only'}
    (output_root / 'docs/wrist_visual_clip.json').write_text(json.dumps(report, indent=2) + '\n')


def fk(r, angles):
    import numpy as np
    from scipy.spatial.transform import Rotation

    links = {l.get('name') for l in r.findall('link')}
    js = r.findall('joint')
    children = {j.find('child').get('link') for j in js}
    roots = links - children
    assert len(roots) == 1
    transforms = {next(iter(roots)): np.eye(4)}
    pending = list(js)
    while pending:
        progress = False
        for j in pending[:]:
            parent = j.find('parent').get('link')
            if parent not in transforms:
                continue
            t = pose(j.find('origin'))
            if j.get('type') != 'fixed':
                axis = vec(j.find('axis'), 'xyz', '1 0 0')
                axis /= np.linalg.norm(axis)
                turn = np.eye(4)
                turn[:3, :3] = Rotation.from_rotvec(axis * angles.get(j.get('name'), 0)).as_matrix()
                t = t @ turn
            transforms[j.find('child').get('link')] = transforms[parent] @ t
            pending.remove(j)
            progress = True
        if not progress:
            raise ValueError('Cycle or disconnected joint')
    return transforms


def collision_exclusions(robot):
    links = {link.attrib['name']: link for link in robot.findall('link')}
    joints = robot.findall('joint')
    welded_parent = {joint.find('child').attrib['link']: joint.find('parent').attrib['link']
                     for joint in joints if joint.get('type') == 'fixed'}

    def representative(name):
        while name in welded_parent:
            name = welded_parent[name]
        return name

    # Exclude collidable links in the same welded body or across one movable joint.
    adjacent = {
        frozenset((representative(joint.find('parent').attrib['link']),
                   representative(joint.find('child').attrib['link'])))
        for joint in joints if joint.get('type') != 'fixed'
    }
    collidable = [name for name, link in links.items() if link.find('collision') is not None]
    for first, second in itertools.combinations(collidable, 2):
        a, b = representative(first), representative(second)
        if a == b or frozenset((a, b)) in adjacent:
            yield first, second
    extra = json.loads((ROOT / 'config/collision_exclusions.json').read_text())
    for pair in extra['pairs']:
        if pair['body1'] in links and pair['body2'] in links:
            yield pair['body1'], pair['body2']


def validate_collision_meshes(path, scene, robot):
    assets = {mesh.attrib['name']: mesh for mesh in scene.findall('asset/mesh')}
    geoms = {geom.attrib['name']: geom.attrib['mesh']
             for geom in scene.findall(".//geom[@class='collision'][@mesh]")}
    expected = {}
    for link in robot.findall('link'):
        for index, collision in enumerate(link.findall('collision')):
            mesh = collision.find('geometry/mesh')
            if mesh is not None:
                expected[f"{link.attrib['name']}_collision_{index}"] = mesh
    if geoms.keys() != expected.keys():
        raise ValueError(f'{path.name}: mesh collision geoms differ from URDF '
                         f'(missing: {sorted(expected.keys() - geoms.keys())}, '
                         f'extra: {sorted(geoms.keys() - expected.keys())})')
    for name, mesh in expected.items():
        asset = assets.get(geoms[name])
        expected_file = collision_mesh_file(mesh.attrib['filename']).as_posix()
        if (asset is None or asset.get('file') != expected_file
                or tuple(vec(asset, 'scale', '1 1 1')) != tuple(vec(mesh, 'scale', '1 1 1'))):
            raise ValueError(f'{path.name}: {name!r} must reference {expected_file} at the URDF mesh scale')


def validate_actuators(mujoco, path, model, robot):
    import numpy as np

    joints = [joint for joint in robot.findall('joint') if joint.attrib['type'] != 'fixed']
    if model.nu != len(joints):
        raise ValueError(f'{path.name}: expected {len(joints)} torque actuators, found {model.nu}')
    for joint in joints:
        name = joint.attrib['name']
        effort = float(joint.find('limit').attrib['effort'])
        motor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f'{name}_motor')
        if motor_id < 0:
            raise ValueError(f'{path.name}: missing torque actuator for {name!r}')
        motor = model.actuator(motor_id)
        if (motor.trntype[0] != mujoco.mjtTrn.mjTRN_JOINT
                or motor.trnid[0] != model.joint(name).id
                or tuple(motor.gear) != (1, 0, 0, 0, 0, 0)
                or motor.dyntype[0] != mujoco.mjtDyn.mjDYN_NONE
                or motor.gaintype[0] != mujoco.mjtGain.mjGAIN_FIXED or motor.gainprm[0] != 1
                or motor.biastype[0] != mujoco.mjtBias.mjBIAS_NONE):
            raise ValueError(f'{path.name}: {motor.name!r} must directly drive joint {name!r}')
        if (not motor.ctrllimited[0] or not motor.forcelimited[0]
                or not np.allclose(motor.ctrlrange, (-effort, effort), atol=0, rtol=1e-15)
                or not np.allclose(motor.forcerange, (-effort, effort), atol=0, rtol=1e-15)):
            raise ValueError(f'{path.name}: {motor.name!r} control and force limits must match '
                             f'URDF effort ±{effort:g}')


def validate_sensors(mujoco, path, model, robot):
    links = {link.attrib['name'] for link in robot.findall('link')}
    specs = (('gyro', mujoco.mjtSensor.mjSENS_GYRO, 3),
             ('accelerometer', mujoco.mjtSensor.mjSENS_ACCELEROMETER, 3),
             ('quat', mujoco.mjtSensor.mjSENS_FRAMEQUAT, 4))
    expected = {f'{link}_{suffix}': (link, kind, dim)
                for link in IMU_LINKS if link in links for suffix, kind, dim in specs}
    actual = {model.sensor(index).name for index in range(model.nsensor)}
    if actual != expected.keys() or model.nsensor != len(expected):
        raise ValueError(f'{path.name}: IMU sensors differ from model configuration '
                         f'(missing: {sorted(expected.keys() - actual)}, extra: {sorted(actual - expected.keys())})')
    for name, (link, kind, dim) in expected.items():
        sensor = model.sensor(name)
        site = model.site(f'{link}_site')
        if (sensor.type[0] != kind or sensor.dim[0] != dim
                or sensor.objtype[0] != mujoco.mjtObj.mjOBJ_SITE or sensor.objid[0] != site.id
                or sensor.refid[0] != -1 or site.bodyid[0] != model.body(link).id
                or tuple(site.pos) != (0, 0, 0) or tuple(site.quat) != (1, 0, 0, 0)):
            raise ValueError(f'{path.name}: {name!r} must measure the {link!r} frame')


def validate_mjcf(mujoco, path, robot):
    import numpy as np
    from model_inertials import read_inertials

    scene = ET.parse(path).getroot()
    if scene.get('model') != path.stem:
        raise ValueError(f'{path.name}: expected model name {path.stem!r}, found {scene.get("model")!r}')
    validate_collision_meshes(path, scene, robot)
    model = mujoco.MjModel.from_xml_path(str(path))
    inertials = read_inertials(robot)
    stats = validate_compiled_inertials(mujoco, model, inertials)
    validate_actuators(mujoco, path, model, robot)
    validate_sensors(mujoco, path, model, robot)
    declared = scene.findall('contact/exclude')
    actual = {tuple(sorted((node.attrib['body1'], node.attrib['body2']))) for node in declared}
    expected = {tuple(sorted(pair)) for pair in collision_exclusions(robot)}
    if actual != expected or len(declared) != len(actual) or model.nexclude != len(actual):
        raise ValueError(f'{path.name}: contact excludes differ from URDF and collision_exclusions.json '
                         f'(missing: {sorted(expected - actual)}, extra: {sorted(actual - expected)}, '
                         f'declared: {len(declared)}, unique: {len(actual)}, compiled: {model.nexclude})')

    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
    mujoco.mj_forward(model, data)
    angles = {joint.attrib['name']: data.qpos[model.joint(joint.attrib['name']).qposadr[0]]
              for joint in robot.findall('joint') if joint.get('type') != 'fixed'}
    base = data.body('base_link')
    base_rotation = base.xmat.reshape(3, 3)
    for name, transform in fk(robot, angles).items():
        body = data.body(name)
        try:
            np.testing.assert_allclose(body.xpos, base.xpos + base_rotation @ transform[:3, 3],
                                       atol=1e-10, rtol=0)
            np.testing.assert_allclose(body.xmat.reshape(3, 3), base_rotation @ transform[:3, :3],
                                       atol=1e-10, rtol=0)
        except AssertionError as exc:
            raise ValueError(f'{path.name}: {name!r} pose at home differs from URDF') from exc
    print(f'{path.stem}: validated {len(inertials)} bodies, total mass {stats["total_mass_kg"]:.11f} kg, '
          f'{model.nexclude} contact excludes')


def write_mjcf(r, stem, output_root, *, skip_mujoco_validation):
    import numpy as np
    import trimesh
    from model_inertials import check_body_coverage, read_inertials

    inertials = read_inertials(r)
    joints = r.findall('joint')
    links = {l.get('name'): l for l in r.findall('link')}
    child_joint = {j.find('child').get('link'): j for j in joints}
    children = {}
    for j in joints:
        children.setdefault(j.find('parent').get('link'), []).append(j)
    root_name = next(iter(set(links) - set(child_joint)))
    active = [j for j in joints if j.get('type') != 'fixed']
    # Legal rest pose, not a standing controller target.
    home = {j.get('name'): float(np.clip(0, float(j.find('limit').get('lower')),
                                          float(j.find('limit').get('upper')))) for j in active}
    transforms = fk(r, home)
    minimum = float('inf')
    for name, link in links.items():
        for col in link.findall('collision'):
            t = transforms[name] @ pose(col.find('origin'))
            if is_capsule_core(col):
                core = col.find('geometry/cylinder')
                radius = float(core.get('radius'))
                half_length = float(core.get('length')) / 2
                lowest = t[2, 3] - abs(t[2, 2]) * half_length - radius
            else:
                mesh = col.find('geometry/mesh')
                p = mesh_path(mesh.get('filename'), output_root)
                v = trimesh.load(p, force='mesh').vertices * vec(mesh, 'scale', '1 1 1')
                # Only world Z is needed. Contract with that row without calling BLAS matmul.
                heights = np.einsum('ij,j->i', v, t[2, :3]) + t[2, 3]
                if not np.isfinite(heights).all():
                    raise ValueError(f'{stem}: non-finite collision vertex heights in {p}')
                lowest = float(heights.min())
            minimum = min(minimum, lowest)
    lift = -minimum + 0.002
    m = ET.Element('mujoco', model=stem)
    ET.SubElement(m, 'compiler', angle='radian', autolimits='true',
                  meshdir='..', inertiafromgeom='false', fusestatic='false', balanceinertia='false')
    ET.SubElement(m, 'option', timestep='0.002', gravity='0 0 -9.81', integrator='implicitfast')
    defaults = ET.SubElement(m, 'default')
    visual = ET.SubElement(defaults, 'default', {'class': 'visual'})
    ET.SubElement(visual, 'geom', type='mesh', contype='0', conaffinity='0', group='2', density='0')
    collision = ET.SubElement(defaults, 'default', {'class': 'collision'})
    ET.SubElement(collision, 'geom', type='mesh', contype='1', conaffinity='1', group='3', density='0',
                  friction='0.8 0.005 0.0001', rgba='0.9 0.4 0.2 0.25')
    asset = ET.SubElement(m, 'asset')
    assets = {}
    mesh_ids = itertools.count()

    def get_asset(mesh, is_collision):
        p = mesh_path(mesh.get('filename'), output_root)
        if not p.is_file():
            raise FileNotFoundError(f'Missing mesh for {stem}: {p}')
        scale = mesh.get('scale', '1 1 1')
        rel = p.relative_to(output_root)
        kind = 'collision' if is_collision else 'visual'
        key = (str(rel), scale, kind)
        if key not in assets:
            name = f'{kind}_{next(mesh_ids)}'
            if is_collision:
                target = output_root / collision_mesh_file(mesh.attrib['filename'])
                target.parent.mkdir(parents=True, exist_ok=True)
                trimesh.load(p, force='mesh').convex_hull.export(target)
                rel = target.relative_to(output_root)
            ET.SubElement(asset, 'mesh', name=name, file=rel.as_posix(), scale=scale)
            assets[key] = name
        return assets[key]

    world = ET.SubElement(m, 'worldbody')
    ET.SubElement(world, 'light', pos='0 -2 4', dir='0 0 -1')
    ET.SubElement(world, 'geom', name='floor', type='plane', size='4 4 0.1',
                  rgba='0.22 0.25 0.28 1', friction='0.8 0.005 0.0001')
    order = []

    def body(name, parent_xml):
        j = child_joint.get(name)
        t = pose(j.find('origin')) if j is not None else np.eye(4)
        if j is None:
            t[2, 3] = lift
        b = ET.SubElement(parent_xml, 'body', name=name, pos=fmt(t[:3, 3]), quat=quat(t[:3, :3]))
        if j is None:
            ET.SubElement(b, 'freejoint', name='floating_base')
        elif j.get('type') != 'fixed':
            lim = j.find('limit')
            axis = vec(j.find('axis'), 'xyz', '1 0 0')
            axis /= np.linalg.norm(axis)
            ET.SubElement(b, 'joint', name=j.get('name'), type='hinge', axis=fmt(axis),
                          range=f"{lim.get('lower')} {lim.get('upper')}", damping='0', armature='0')
            order.append(j)
        mass, com, mat = inertials[name]
        ET.SubElement(b, 'inertial', pos=fmt(com), mass=f'{mass:.16g}',
                      fullinertia=fmt([mat[0, 0], mat[1, 1], mat[2, 2],
                                       mat[0, 1], mat[0, 2], mat[1, 2]]))
        for kind in ['visual', 'collision']:
            for index, shape in enumerate(links[name].findall(kind)):
                if kind == 'collision' and index == 0 and is_capsule_core(shape):
                    # Reserve the published ID of the ankle mesh replaced by these capsules.
                    next(mesh_ids)
                mesh = shape.find('geometry/mesh')
                t = pose(shape.find('origin'))
                attrs = {'name': f'{name}_{kind}_{index}', 'class': kind,
                         'pos': fmt(t[:3, 3]), 'quat': quat(t[:3, :3])}
                if mesh is not None:
                    attrs['mesh'] = get_asset(mesh, kind == 'collision')
                else:
                    primitive = list(shape.find('geometry'))[0]
                    attrs['type'] = 'capsule' if is_capsule_core(shape) else primitive.tag
                    if primitive.tag == 'box':
                        attrs['size'] = fmt(vec(primitive, 'size') / 2)
                    elif primitive.tag == 'cylinder':
                        attrs['size'] = fmt([float(primitive.get('radius')), float(primitive.get('length')) / 2])
                    else:
                        raise ValueError(primitive.tag)
                if kind == 'visual':
                    color = shape.find('material/color')
                    attrs['rgba'] = color.get('rgba') if color is not None else '0.75 0.78 0.82 1'
                ET.SubElement(b, 'geom', attrs)
        if name in IMU_LINKS:
            ET.SubElement(b, 'site', name=name + '_site', size='0.005', rgba='0 1 0 1')
        for child in children.get(name, []):
            body(child.find('child').get('link'), b)

    body(root_name, world)
    contact = ET.SubElement(m, 'contact')
    for first, second in collision_exclusions(r):
        ET.SubElement(contact, 'exclude', body1=first, body2=second)
    actuators = ET.SubElement(m, 'actuator')
    for j in order:
        effort = float(j.find('limit').get('effort'))
        ET.SubElement(actuators, 'motor', name=j.get('name') + '_motor', joint=j.get('name'),
                      gear='1', ctrllimited='true', ctrlrange=fmt([-effort, effort]),
                      forcelimited='true', forcerange=fmt([-effort, effort]))
    sensors = ET.SubElement(m, 'sensor')
    for name in IMU_LINKS:
        if name in links:
            for tag in ['gyro', 'accelerometer']:
                ET.SubElement(sensors, tag, name=name + '_' + tag, site=name + '_site')
            ET.SubElement(sensors, 'framequat', name=name + '_quat', objtype='site', objname=name + '_site')
    keys = ET.SubElement(m, 'keyframe')
    ET.SubElement(keys, 'key', name='home', qpos=fmt([0, 0, lift, 1, 0, 0, 0] + [home[j.get('name')] for j in order]))
    apply_scene_visuals(m)
    bodies = world.findall('.//body')
    check_body_coverage(inertials, [b.attrib['name'] for b in bodies], stem)
    for b in bodies:
        if len(b.findall('inertial')) != 1:
            raise ValueError(f'MJCF body {b.attrib["name"]!r} must declare exactly one <inertial>')
    path = output_root / 'mujoco' / f'{stem}.xml'
    write_xml(m, path)
    if skip_mujoco_validation:
        print(f'{stem}: MuJoCo validation skipped by explicit request')
    else:
        try:
            import mujoco
        except ImportError as exc:
            raise RuntimeError('MuJoCo is required to validate MJCF. '
                               'Use --skip-mujoco-validation only for offline export.') from exc
        validate_mjcf(mujoco, path, r)
    return {'joint_order': [j.get('name') for j in order], 'home': home, 'base_height': lift,
            'actuation': 'independent torque motors; no physical tendon coupling specified',
            'velocity_limits': {j.get('name'): float(j.find('limit').get('velocity')) for j in order},
            'velocity_limit_note': 'URDF metadata only; MJCF motors do not enforce joint speed limits'}


def parameter_tables(r, stem, output_root):
    out = output_root / '关键参数'
    with (out / f'{stem}_links.csv').open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(['link', 'mass_kg', 'com_xyz_m', 'inertial_rpy_rad', 'ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'])
        for link in r.findall('link'):
            node = link.find('inertial')
            i = node.find('inertia')
            w.writerow([link.get('name'), node.find('mass').get('value'), fmt(vec(node.find('origin'), 'xyz')),
                        fmt(vec(node.find('origin'), 'rpy'))] + [i.get(k) for k in ['ixx','ixy','ixz','iyy','iyz','izz']])
    with (out / f'{stem}_joints.csv').open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(['joint','type','parent','child','xyz_m','rpy_rad','axis','lower_rad','upper_rad','effort_Nm','velocity_rad_s'])
        for j in r.findall('joint'):
            lim = j.find('limit')
            w.writerow([j.get('name'), j.get('type'), j.find('parent').get('link'), j.find('child').get('link'),
                        fmt(vec(j.find('origin'), 'xyz')), fmt(vec(j.find('origin'), 'rpy')),
                        j.find('axis').get('xyz') if j.find('axis') is not None else ''] +
                       [lim.get(k, '') if lim is not None else '' for k in ['lower','upper','effort','velocity']])


def publish_outputs(output_root):
    # The temporary directory is on the same filesystem. Publish meshes before XML references.
    outputs = [p for p in output_root.rglob('*') if not p.is_symlink() and p.is_file()]
    for path in sorted(outputs, key=lambda p: (p.suffix in ('.xml', '.urdf'), p)):
        dest = ROOT / path.relative_to(output_root)
        dest.parent.mkdir(parents=True, exist_ok=True)
        path.replace(dest)


def make_mjcf(r, stem, *, skip_mujoco_validation=False):
    """Generate a single variant while keeping the previous outputs on failure."""
    with tempfile.TemporaryDirectory(prefix='.c1-mjcf-', dir=ROOT) as tmp:
        output = Path(tmp)
        (output / 'mujoco').mkdir()
        (output / 'meshes').symlink_to(ROOT / 'meshes', target_is_directory=True)
        info = write_mjcf(r, stem, output, skip_mujoco_validation=skip_mujoco_validation)
        publish_outputs(output)
    return info


def build_urdfs(output_root):
    """Assemble every URDF from the captured body and hand inputs."""
    base = snapshot('body')
    base.set('name', PKG)
    compiler = base.find('mujoco/compiler')
    compiler.attrib.pop('meshdir', None)
    compiler.set('boundmass', '0')
    compiler.set('fusestatic', 'false')
    apply_foot_collisions(base)
    apply_display_colors(base)
    with_dummyhands = copy.deepcopy(base)
    with_dummyhands.set('name', PKG + '_with_dummy_hands')
    apply_wrist_visuals(with_dummyhands)
    dummy_hands = ET.parse(ROOT / 'docs/source/dummy_hands.urdf.xml').getroot()
    with_dummyhands.extend(dummy_hands)

    with_hands = copy.deepcopy(base)
    with_hands.set('name', PKG + '_with_hands')
    apply_wrist_visuals(with_hands)
    mounts = json.loads((ROOT / 'config/hand_mounts.json').read_text())
    for side, group in [('L', 'left_hand'), ('R', 'right_hand')]:
        hand = snapshot(group)
        apply_display_colors(hand)
        write_xml(hand, output_root / 'urdf' / f'ubt_{group}_v3_lite.urdf')
        for node in hand:
            if node.tag in ['link', 'joint', 'material']:
                with_hands.append(copy.deepcopy(node))
        spec = mounts[side]
        j = ET.SubElement(with_hands, 'joint', name=side + '_hand_mount_joint', type='fixed')
        ET.SubElement(j, 'parent', link=spec['parent'])
        ET.SubElement(j, 'child', link=spec['child'])
        ET.SubElement(j, 'origin', xyz=fmt(spec['xyz']), rpy=fmt(spec['rpy']))
    models = {'walker_c1': base, 'walker_c1_with_hands': with_hands,
              'walker_c1_with_dummyhands': with_dummyhands}
    for stem, r in models.items():
        write_xml(r, output_root / 'urdf' / f'{stem}.urdf')
    return models


def build_all(output_root, *, skip_mujoco_validation, urdf_only=False):
    models = build_urdfs(output_root)
    if urdf_only:
        return
    prepare_wrist_visuals(output_root)
    for stem, r in models.items():
        info = write_mjcf(r, stem, output_root, skip_mujoco_validation=skip_mujoco_validation)
        if stem in ('walker_c1', 'walker_c1_with_hands'):
            parameter_tables(r, stem, output_root)
            (output_root / 'config' / f'{stem}_joints.json').write_text(json.dumps(info, indent=2) + '\n')


def main(*, skip_mujoco_validation=False, urdf_only=False):
    with tempfile.TemporaryDirectory(prefix='.c1-build-', dir=ROOT) as tmp:
        output = Path(tmp)
        (output / 'urdf').mkdir()
        if not urdf_only:
            for name in ('config', 'docs', 'meshes', 'mujoco', '关键参数'):
                (output / name).mkdir()
            for name in (*GROUPS.values(), 'dummy_hand'):
                (output / 'meshes' / name).symlink_to(ROOT / 'meshes' / name, target_is_directory=True)
        build_all(output, skip_mujoco_validation=skip_mujoco_validation, urdf_only=urdf_only)
        publish_outputs(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf-only', action='store_true',
                        help='Build the three complete robot URDFs and both standalone hand URDFs.')
    parser.add_argument('--skip-mujoco-validation', action='store_true',
                        help='Export offline without MuJoCo. Source inertias and meshes are still required.')
    args = parser.parse_args()
    try:
        main(skip_mujoco_validation=args.skip_mujoco_validation, urdf_only=args.urdf_only)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'Error: {exc}\n')
