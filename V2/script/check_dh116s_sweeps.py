#!/usr/bin/env python3
"""Measure finger contact and follower limits for the two documented DH116S sweeps."""

from pathlib import Path

import mujoco
import numpy as np


def run_sweep(model, fractions, *, hold_thumb_root=False):
    data = mujoco.MjData(model)
    home = model.key('home').id
    mujoco.mj_resetDataKeyframe(model, data, home)
    mujoco.mj_forward(model, data)

    drives = [i for i in range(model.nu) if model.actuator(i).name.endswith('_position')]
    low, high = model.actuator_ctrlrange[drives].T.copy()
    if hold_thumb_root:
        low = data.ctrl[drives].copy()
        for index, actuator in enumerate(drives):
            if model.actuator(actuator).name.endswith('_finger11_position'):
                high[index] = low[index]

    followers = model.eq_obj1id[model.eq_type == mujoco.mjtEq.mjEQ_JOINT]
    qpos = model.jnt_qposadr[followers]
    lower, upper = model.jnt_range[followers].T
    minimum = maximum = data.qpos[qpos].copy()
    geom_names = [model.geom(i).name for i in range(model.ngeom)]
    deepest, pair = 0.0, None
    for fraction in fractions:
        data.ctrl[drives] = low + fraction * (high - low)
        mujoco.mj_step(model, data)
        minimum = np.minimum(minimum, data.qpos[qpos])
        maximum = np.maximum(maximum, data.qpos[qpos])
        for contact in data.contact:
            a, b = (geom_names[i] for i in contact.geom)
            if '_hand_finger' in a and '_hand_finger' in b and contact.dist < deepest:
                deepest, pair = contact.dist, (a, b)

    if any(data.warning.number) or not np.all(np.isfinite(data.qpos)):
        raise RuntimeError('MuJoCo reported an invalid state or a warning during the sweep')
    if pair:
        print(f'  Deepest finger contact: {deepest * 1000:.3f} mm ({pair[0]} / {pair[1]})')
    else:
        print('  No penetrating finger contact')
    margin = np.minimum(minimum - lower, upper - maximum)
    for index, joint in enumerate(followers):
        name = model.joint(joint).name
        print(f'  {name}: observed [{minimum[index]:.6f}, {maximum[index]:.6f}] rad, '
              f'limits [{lower[index]:.6f}, {upper[index]:.6f}] rad, '
              f'minimum margin {margin[index] * 1000:+.3f} mrad')


def main():
    path = Path(__file__).resolve().parents[1] / 'mujoco/walker_c1_with_dh116s.xml'
    model = mujoco.MjModel.from_xml_path(str(path))
    model.opt.gravity[:] = 0
    step = model.opt.timestep
    print(f'MuJoCo {mujoco.__version__}, timestep {step * 1000:g} ms, gravity disabled')

    one_second = round(1 / step)
    phase = np.arange(2 * one_second) / one_second
    synchronized = np.r_[np.minimum(phase, 1), np.maximum(1 - phase, 0)]
    print('Synchronized sweep (1 s up, 1 s hold, 1 s down, 1 s hold)')
    run_sweep(model, synchronized)

    ramp = round(3 / step)
    held_thumb = np.r_[np.linspace(0, 1, ramp), np.ones(round(0.5 / step)),
                       np.linspace(1, 0, ramp)]
    print('Thumb-root command held (3 s up, 0.5 s hold, 3 s down)')
    run_sweep(model, held_thumb, hold_thumb_root=True)


if __name__ == '__main__':
    main()
