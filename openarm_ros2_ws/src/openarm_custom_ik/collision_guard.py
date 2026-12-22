"""Collision geometry shared by Humble IK and the standalone Isaac adapter."""
import ctypes as ct
from itertools import product
from pathlib import Path
import weakref
from xml.etree import ElementTree as ET

import numpy as np

PLATFORM_SIZE = (2., 2., .02)
PLATFORM_CENTER = (0., 0., -.012)
GAP = .003  # metres between non-adjacent hulls
SIDES = ('right', 'left')


def vector(node, key, default='0 0 0'):
    return np.fromstring(node.get(key, default), sep=' ')


def origin(node):
    out = np.eye(4)
    o = node.find('origin')
    if o is not None:
        out[:3, 3] = vector(o, 'xyz')
        rpy = vector(o, 'rpy')
        a, b, c = np.cos(rpy)
        x, y, z = np.sin(rpy)
        out[:3, :3] = [[b*c, x*y*c-a*z, a*y*c+x*z],
                       [b*z, x*y*z+a*c, a*y*z-x*c], [-y, x*b, a*b]]
    return out


def box(size):
    return np.array(list(product([-.5, .5], repeat=3))) * size


def vertices(geometry):
    mesh = geometry.find('mesh')
    if mesh is None:
        return box(vector(geometry.find('box'), 'size'))
    # The v2 collision assets are binary STL, with 50 bytes per triangle.
    data = Path(mesh.get('filename')).read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    if len(data) != 84 + 50 * count or not count:
        raise ValueError(f'Invalid collision STL {mesh.attrib}')
    points = np.ndarray((count, 3, 3), '<f4', data, 96, (50, 12, 4))
    return points.reshape(-1, 3) * vector(mesh, 'scale', '1 1 1')


def bounds(points):
    return np.r_[points.min(axis=0), points.max(axis=0)]


def native():
    lib = ct.CDLL(str(Path(__file__).with_name('libopenarm_hulls.so')))
    doubles = np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')
    ints = np.ctypeslib.ndpointer(np.int32, flags='C_CONTIGUOUS')
    lib.create_hulls.restype = ct.c_void_p
    lib.add_hull.argtypes = [ct.c_void_p, ct.c_int, doubles, ct.c_int]
    lib.add_hull.restype = None
    lib.free_hulls.argtypes = [ct.c_void_p]
    lib.free_hulls.restype = None
    lib.first_contact.argtypes = [ct.c_void_p, doubles, ct.c_int, ints, ct.c_int, ct.c_double, ints]
    return lib


class CollisionGuard:
    """Merge fixed links as in PhysX. A moving body's index is its joint index + 1."""
    def __init__(self, folder, arms):
        self.mount_shift = {s: arms[s].get('mount_shift') for s in SIDES}
        self.lib = native()
        self.handle = self.lib.create_hulls()
        weakref.finalize(self, self.lib.free_hulls, self.handle)
        self.names = [name for side in SIDES for name in arms[side]['names']]
        self.labels = []
        self.shapes = {}
        self.adjacent = set()
        self.parents = np.full(len(self.names) + 2, -1, dtype=np.int32)
        self.joints = []
        robot = ET.parse(Path(folder) / 'OpenArm.urdf')
        links = {l.get('name'): l for l in robot.findall('link')}

        def walk(name, body, offset, root):
            for collision in links[name].findall('collision'):
                points = vertices(collision.find('geometry'))
                transform = offset @ origin(collision)
                local = points @ transform[:3, :3].T + transform[:3, 3]
                self._add(body, name, local)
                self.shapes.setdefault(root, []).append(bounds(local))
            for joint in robot.findall(f"joint/parent[@link='{name}']/.."):
                child = joint.find('child').get('link')
                base = offset @ origin(joint)
                if joint.get('type') == 'fixed':
                    walk(child, body, base, root)
                    continue
                index = self.names.index(joint.get('name')) + 1
                self.parents[index] = body
                self.adjacent.add((root, child))
                x, y, z = vector(joint.find('axis'), 'xyz')
                skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
                self.joints.append((index, body, base, skew, skew @ skew))
                walk(child, index, np.eye(4), child)

        walk('world', 0, np.eye(4), 'world')
        if (len(self.joints) != 14 or len(self.shapes) != 15 or
                len(self.labels) != len(robot.findall('link/collision'))):
            raise ValueError('Incomplete OpenArm collision model')
        # The fixed base and platform never move relative to one another.
        self.parents[-1] = 0
        self.lab = 'optical_table' in links
        if self.lab:
            for name in ('mount_plate', 'optical_table'):
                joint = robot.find(f"joint/child[@link='{name}']/..")
                if (joint.get('type') != 'fixed' or joint.find('parent').get('link') != 'world'
                        or name not in self.labels):
                    raise ValueError(f'Invalid environment: {name}')
        else:
            self._add(len(self.parents)-1, 'Platform', box(PLATFORM_SIZE) + PLATFORM_CENTER)

    def _add(self, body, link, points):
        points = np.ascontiguousarray(points, dtype=np.float64)
        if len(points) < 4 or not np.isfinite(points).all() or np.any(np.ptp(points, axis=0) <= 0):
            raise ValueError(f'Invalid collision shape on {link}')
        self.labels.append(link.removeprefix('openarm_'))
        self.lib.add_hull(self.handle, body, points, len(points))

    def frames(self, q):
        # Batched URDF forward kinematics, including each joint's local axis.
        world = np.tile(np.eye(4), (len(q), len(self.parents), 1, 1))
        for i, parent, base, skew, squared in self.joints:
            angle = q[:, i-1, None, None]
            rotation = np.eye(3) + np.sin(angle)*skew + (1.-np.cos(angle))*squared
            local = world[:, parent] @ base
            world[:, i, :3, 3] = local[:, :3, 3]
            world[:, i, :3, :3] = local[:, :3, :3] @ rotation
        return np.ascontiguousarray(world[:, :, :3, :])

    def check(self, current, plans):
        """current maps side -> measured angles. plans maps side -> (remaining s, goal)."""
        start = np.concatenate([current[s] for s in SIDES])
        if (start.shape != (14,) or not np.isfinite(start).all()
                or np.max(np.abs(start)) > 2*np.pi):
            return 'Invalid bimanual feedback'
        for side, (duration, goal) in plans.items():
            if (side not in SIDES or not 0 < duration < np.inf or np.shape(goal) != (7,)
                    or not np.isfinite(goal).all() or np.max(np.abs(goal)) > 2*np.pi):
                return 'Invalid trajectory'
        times = sorted({duration for duration, _ in plans.values()}) or [0.]
        previous = start
        for t in times:
            # Split at each finish time so the faster arm then holds its goal.
            end = start.copy()
            for i, side in enumerate(SIDES):
                if side in plans:
                    duration, goal = plans[side]
                    sl = slice(7*i, 7*i+7)
                    end[sl] += min(1., t/duration) * (goal - start[sl])
            steps = max(1, int(np.ceil(np.max(np.abs(end-previous)) / np.deg2rad(.2))))
            frames = self.frames(np.linspace(previous, end, steps+1))
            hit = np.empty(2, dtype=np.int32)
            k = self.lib.first_contact(self.handle, frames, len(frames), self.parents,
                                       len(self.parents), GAP, hit)
            if k >= 0:
                return f'Collision: {self.labels[hit[0]]} / {self.labels[hit[1]]}'
            previous = end
        return ''
