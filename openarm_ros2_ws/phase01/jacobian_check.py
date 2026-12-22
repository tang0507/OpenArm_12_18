"""Offline world-frame TCP derivatives. No ROS graph or actuator I/O."""
import numpy as np
import PyKDL as kdl
from scipy.spatial.transform import Rotation

from model import ArmFrame, DOWN, INITIAL, LEFT_PALM, PALM, ik


SEED = 20261220
N_RANDOM = 64
STEPS = (1e-4, 1e-5, 1e-6)


def urdf_fk(robot, arm):
    """Build each actual URDF chain, independent of the solver's mirror convention."""
    by_child = {j.find('child').get('link'): j for j in robot.findall('joint')}
    child = LEFT_PALM if arm.left else PALM
    chain = []
    indices = []
    while child != 'world':
        joint = by_child[child]
        origin = joint.find('origin')
        offset = kdl.Frame(
            kdl.Rotation.RPY(*map(float, origin.get('rpy', '0 0 0').split())),
            kdl.Vector(*map(float, origin.get('xyz', '0 0 0').split())))
        index = axis = None
        if joint.get('type') != 'fixed':
            assert joint.get('type') == 'revolute'
            index = arm.names.index(joint.get('name'))
            axis = kdl.Vector(*map(float, joint.find('axis').get('xyz').split()))
            indices.append(index)
        chain.append((offset, index, axis))
        child = joint.find('parent').get('link')
    assert sorted(indices) == list(range(7))

    def evaluate(q):
        tcp = kdl.Frame()
        for offset, index, axis in reversed(chain):
            tcp = tcp * offset
            if index is not None:
                tcp = tcp * kdl.Frame(kdl.Rotation.Rot(axis, q[index]))
        return np.array(list(tcp.p)), np.array([[tcp.M[i, j] for j in range(3)]
                                                for i in range(3)])
    return evaluate


def predicted_jacobian(arm, q):
    # Test the proposed mapping here only. Rotation rate is an axial vector.
    _, _, j = ik.kinematics(0, arm.signs * q)
    angular = -arm.S if arm.left else arm.S
    return np.vstack((arm.S @ j[:3], angular @ j[3:])) * arm.signs


def difference(fk, q, direction, step):
    p0, r0 = fk(q - step * direction)
    p1, r1 = fk(q + step * direction)
    # World (spatial) angular velocity, evaluated at the palm, not Euler rates.
    return np.r_[p1 - p0, Rotation.from_matrix(r1 @ r0.T).as_rotvec()] / (2 * step)


def error_stats(errors, limit):
    values = np.asarray(errors)
    assert np.isfinite(values).all() and np.max(np.abs(values)) < limit
    result = {}
    for name, part in [('linear', values[:, :3]), ('angular', values[:, 3:])]:
        result[name] = dict(max_abs=float(np.abs(part).max()),
                            rms=float(np.sqrt(np.mean(part ** 2))))
        if part.ndim == 3:
            result[name]['max_abs_by_joint'] = np.abs(part).max(axis=(0, 1)).tolist()
    return result


def check_side(robot, cfg, side):
    arm = ArmFrame(side, cfg.get('mount_shift'))
    reference = urdf_fk(robot, arm)
    lo, hi = np.array(cfg['limits']).T
    seed = SEED + int(arm.left)
    rng = np.random.default_rng(seed)
    # Keep the central differences inside the joint limits. Zero J4 is special.
    poses = rng.uniform(lo + .03, hi - .03, (N_RANDOM, 7))
    poses = np.vstack((poses, arm.signs * INITIAL, arm.signs * np.array(
        [0., 0., 0., .001, 0., 0., 0.])))
    assert np.all((poses - max(STEPS) > lo) & (poses + max(STEPS) < hi))
    speeds = rng.uniform(-.3, .3, poses.shape)
    jacobians = np.array([predicted_jacobian(arm, q) for q in poses])
    twists = np.einsum('nij,nj->ni', jacobians, speeds)
    assert jacobians.shape == (len(poses), 6, 7)
    report = dict(seed=seed, interior_random=N_RANDOM, total_poses=len(poses),
                  full_rank_random=int(np.count_nonzero(
                      np.linalg.matrix_rank(jacobians[:N_RANDOM]) == 6)))
    assert report['full_rank_random'] >= 20
    for label, fk, tol in [('solver', arm.fk, 1e-7), ('urdf', reference, 1e-5)]:
        results = {}
        for h in STEPS:
            columns = [np.column_stack([difference(fk, q, axis, h) for axis in np.eye(7)])
                       for q in poses]
            mixed = np.array([difference(fk, q, v, h) for q, v in zip(poses, speeds)])
            results[str(h)] = dict(jacobian=error_stats(jacobians - columns, tol),
                                   twist=error_stats(twists - mixed, tol))
            if label == 'urdf' and h == 1e-5:
                for name, block in [('linear', slice(0, 3)), ('angular', slice(3, 6))]:
                    x, y = twists[:, block], mixed[:, block]
                    cosine = (x*y).sum(axis=1)/(np.linalg.norm(x, axis=1)*np.linalg.norm(y, axis=1))
                    results[str(h)]['twist'][name]['min_cosine'] = float(cosine.min())
                    assert cosine.min() > .99999
                if arm.left:
                    # Negative control: treating omega as a polar vector must fail.
                    bad = -jacobians[:, 3:] - np.asarray(columns)[:, 3:]
                    report['wrong_angular_sign_max_abs'] = float(np.max(np.abs(bad)))
                    assert report['wrong_angular_sign_max_abs'] > 1.9
                report['mixed_example'] = dict(q=poses[0].tolist(), qdot=speeds[0].tolist(),
                                               predicted=twists[0].tolist(), fk_fd=mixed[0].tolist())
        report[label] = results

    # At q=0, J4 is on its lower bound. Use a forward derivative on the URDF.
    h = 1.e-6
    j0 = predicted_jacobian(arm, DOWN)
    forward = np.column_stack([difference(reference, DOWN + .5*h*axis, axis, .5*h)
                               for axis in np.eye(7)])
    weighted = j0.copy()
    weighted[3:] *= .20
    report['down'] = dict(rank=int(np.linalg.matrix_rank(j0)),
                          sigma=np.linalg.svd(weighted, compute_uv=False).tolist(),
                          j1_predicted=j0[:, 0].tolist(), j1_urdf_fd=forward[:, 0].tolist(),
                          forward_error=error_stats([j0 - forward], 1.e-5))
    assert np.sign(forward[0, 0]) == (-1 if arm.left else 1)
    assert np.sign(forward[4, 0]) == (1 if arm.left else -1)
    return report
