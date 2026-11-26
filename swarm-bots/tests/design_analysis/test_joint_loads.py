from pathlib import Path

import numpy as np

from examples.mechanical_joint_loads import attitude_envelope, gravity_jacobian, tripod_forces
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


def test_tripod_reactions_balance_weight_and_overturning_moment() -> None:
    feet = np.array([[0., 0., 0.], [2., 1., 0.], [0., 2., 1.]])
    normal = np.cross(feet[1] - feet[0], feet[2] - feet[0])
    normal /= np.linalg.norm(normal)
    distribution = np.array([.24, .31, .45])
    center = distribution @ feet + .2 * normal

    down, reactions = tripod_forces(feet, center, 9.)

    np.testing.assert_allclose(down, -normal)
    np.testing.assert_allclose(reactions, 9. * distribution)
    np.testing.assert_allclose(np.cross(feet - center, -reactions[:, None] * down).sum(axis=0), 0., atol=1e-12)


def test_gravity_loads_match_virtual_work_and_bound_poses_between_samples() -> None:
    path = Path(__file__).resolve().parents[2] / "assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf"
    robot = RobotModel(path.read_bytes())
    yaw, pitch = robot.active[:2]
    masses = {yaw.name: (.012, np.array([.016, 0., .005])),
              pitch.name: (.018, np.array([.024, .007, -.010])),
              pitch.child: (.008, np.array([.001, .010, .038]))}
    acceleration = np.array([-2.4, 1.3, -9.4])
    angles = np.array([.31, -.54, .17, .83, -.45, -.27, .97, .22])

    def potential(q: np.ndarray) -> float:
        state = forward(robot, q)
        frames = state.links | state.joints
        return -sum(m * np.dot(acceleration, frames[name].position + frames[name].rotation @ center)
                    for name, (m, center) in masses.items())

    eps = 1e-6
    increments = np.eye(len(angles)) * eps
    virtual_work = np.array([(potential(angles - diff) - potential(angles + diff)) / (2 * eps) for diff in increments])
    loads = np.einsum("lji,j->li", gravity_jacobian(robot, forward(robot, angles), masses), acceleration)
    np.testing.assert_allclose(loads.ravel(), virtual_work, atol=1e-11, rtol=1e-8)

    force = 5.
    limits = np.asarray([joint.limits or (-np.pi, np.pi) for joint in robot.active])
    samples = np.random.default_rng(42).uniform(*limits.T, size=(1024, 8))
    state = forward(robot, samples)
    envelope = attitude_envelope(robot, masses, {"test": force})["test"]
    observed = (force * np.linalg.norm(state.linear_jacobian, axis=-2)
                + 9.80665 * np.linalg.norm(gravity_jacobian(robot, state, masses), axis=-2))
    assert np.all(observed <= np.asarray(envelope["continuous_upper_nm_by_leg"]) + 1e-12)
