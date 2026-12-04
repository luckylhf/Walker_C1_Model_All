"""Read and apply the DH116S assembly and manufacturer simulation settings."""

import json
import math
import xml.etree.ElementTree as ET


def load_assembly(source, package, settings, *, body_rgba):
    assembly = ET.parse(source).getroot()
    groups = {
        'dh116s_left': ('DH116S_Hand/left_hand', 'L_dh116s_'),
        'dh116s_right': ('DH116S_Hand/right_hand', 'R_dh116s_'),
        'wrist_adapter': ('DH116S_Hand', ''),
    }
    for mesh in assembly.iter('mesh'):
        prefix, directory, filename = mesh.get('filename').rsplit('/', 2)
        if prefix != '../meshes':
            raise ValueError(f'Unexpected DH116S mesh path: {mesh.get("filename")}')
        group, name_prefix = groups[directory]
        # MuJoCo's URDF importer identifies mesh assets by filename stem.
        mesh.set('filename', f'package://{package}/meshes/{group}/{name_prefix}{filename}')
    # Reuse the vendor's contact-enabled finger links. The palm and internal
    # proximal hardware have visual meshes, and the mounting flange collides.
    active = {f'{side}_hand_{name}' for side in 'LR' for name in settings['contact_links']}
    for link in assembly.findall('link'):
        name = link.get('name')
        if name in ('L_wrist_adapter_link', 'R_wrist_adapter_link'):
            for color in link.findall('visual/material/color'):
                color.set('rgba', body_rgba)
        if name.startswith(('L_hand_', 'R_hand_')) and name not in active:
            for collision in link.findall('collision'):
                link.remove(collision)

    # Use the same safe travel as the MJCF thumb drive in the published URDF.
    # The source's full travel maps beyond the follower's stops.
    thumb = settings['couplings']['finger13']
    for side in 'LR':
        driver = assembly.find(f"joint[@name='{side}_hand_{thumb['driver']}']")
        follower = assembly.find(f"joint[@name='{side}_hand_finger13']")
        vendor_lo, vendor_hi = settings['position'][thumb['driver']]['ctrlrange']
        lo, hi = joint_limits(driver)
        safe_lo, safe_hi = command_range((max(lo, vendor_lo), min(hi, vendor_hi)),
                                         joint_limits(follower), thumb['polycoef'], follower.find('mimic'))
        driver.find('limit').attrib.update(lower=f'{safe_lo:g}', upper=f'{safe_hi:g}')
    return assembly


def evaluate(polycoef, angle):
    offset, linear, quadratic = polycoef[:3]
    return offset + linear * angle + quadratic * angle * angle


def joint_limits(joint):
    limit = joint.find('limit')
    return float(limit.get('lower')), float(limit.get('upper'))


def command_range(limit, follower_limit, polycoef, mimic):
    # Leave 5 mrad at the follower stops. Round inward to whole milliradians.
    lo, hi = limit
    if any(polycoef[3:]) or min(polycoef[1] + 2 * polycoef[2] * q for q in (lo, hi)) <= 0:
        raise ValueError('Expected a monotonic quadratic DH116S coupling')
    minimum, maximum = follower_limit
    lower, upper = minimum + .005, maximum - .005
    slope, offset = float(mimic.get('multiplier')), float(mimic.get('offset'))
    valid = [
        i for i in range(math.ceil(1000 * lo), math.floor(1000 * hi) + 1)
        if lower <= evaluate(polycoef, i / 1000) <= upper
        and lower <= slope * i / 1000 + offset <= upper
    ]
    if len(valid) < 2:
        raise ValueError('No valid shared DH116S command interval')
    return valid[0] / 1000, valid[-1] / 1000


def simulation_settings(robot, config_path):
    joints = {j.get('name'): j for j in robot.findall('joint') if j.find('limit') is not None}
    if 'L_hand_finger11' not in joints and 'R_hand_finger11' not in joints:
        return None
    settings = json.loads(config_path.read_text())
    limits = {name: joint_limits(joint) for name, joint in joints.items()}
    positions = {}
    couplings = {}
    for side in 'LR':
        prefix = f'{side}_hand_'
        for name, spec in settings['position'].items():
            positions[prefix + name] = dict(spec)
        for follower, info in settings['couplings'].items():
            follower = prefix + follower
            driver = prefix + info['driver']
            mimic = joints[follower].find('mimic')
            if mimic is None or mimic.get('joint') != driver:
                raise ValueError(f'{follower}: vendor coupling disagrees with URDF mimic driver')
            polycoef = info['polycoef']
            couplings[follower] = (driver, polycoef)
            lo, hi = limits[driver]
            vendor_lo, vendor_hi = positions[driver]['ctrlrange']
            positions[driver]['ctrlrange'] = command_range(
                (max(lo, vendor_lo), min(hi, vendor_hi)), limits[follower], polycoef, mimic
            )
    for name, spec in positions.items():
        lo, hi = limits[name]
        if not lo <= spec['ctrlrange'][0] < spec['ctrlrange'][1] <= hi:
            raise ValueError(f'{name}: actuator range exceeds joint limits')
    return {**settings, 'position': positions, 'couplings': couplings}
