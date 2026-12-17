"""Forward kinematics and jacobians of the dog's legs, read from the URDF (spec 2026-12-17, leg odometry).

A leg is the serial chain of joints from the base link to a foot link. `from_urdf` accepts any XML that has the
<joint> elements, a URDF or robot_dog_core.xacro (xacro files parse as plain XML), so a changed URDF changes the legs.
Plain Python plus numpy, no ROS.
"""
import xml.etree.ElementTree as ET

import numpy as np

FEET = ('FL_foot', 'FR_foot', 'RL_foot', 'RR_foot')


def _vector(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, dtype=float)


def rotation_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def _rotation_axis(axis, angle):
    """Rodrigues' formula; axis is a unit vector."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


class LegChain:
    def __init__(self, name, joints):
        """joints: base-to-foot list of (joint name, revolute?, origin xyz, origin rotation matrix, unit axis)."""
        self.name = name
        self._joints = joints
        self.joint_names = tuple(j[0] for j in joints if j[1])

    @classmethod
    def from_urdf(cls, urdf_xml, foot_link, base_link='base_link'):
        by_child = {}
        for joint in ET.fromstring(urdf_xml).iter('joint'):
            if joint.find('child') is not None:      # the <joint> elements inside <ros2_control> have no parent or child
                by_child[joint.find('child').get('link')] = joint
        chain, link = [], foot_link
        while link != base_link:
            if link not in by_child:
                raise ValueError('no joint chain from %s to %s' % (base_link, foot_link))
            joint = by_child[link]
            origin, axis = joint.find('origin'), joint.find('axis')
            xyz = _vector(origin.get('xyz') if origin is not None else None, (0, 0, 0))
            rpy = _vector(origin.get('rpy') if origin is not None else None, (0, 0, 0))
            axis_xyz = _vector(axis.get('xyz') if axis is not None else None, (1, 0, 0))
            revolute = joint.get('type') in ('revolute', 'continuous')
            chain.append((joint.get('name'), revolute, xyz, rotation_rpy(*rpy), axis_xyz / np.linalg.norm(axis_xyz)))
            link = joint.find('parent').get('link')
        chain.reverse()
        if not any(j[1] for j in chain):
            raise ValueError('%s has no revolute joint to %s' % (foot_link, base_link))
        return cls(foot_link[:-5] if foot_link.endswith('_foot') else foot_link, chain)

    def foot(self, q):
        """(foot position (3,), jacobian d position / d q (3, n)) in the base frame; q in joint_names order."""
        rotation, position = np.eye(3), np.zeros(3)
        axes, origins, index = [], [], 0
        for _, revolute, xyz, origin_rotation, axis in self._joints:
            position = position + rotation @ xyz
            rotation = rotation @ origin_rotation
            if revolute:
                axes.append(rotation @ axis)
                origins.append(position.copy())
                rotation = rotation @ _rotation_axis(axis, q[index])
                index += 1
        jacobian = np.array([np.cross(a, position - o) for a, o in zip(axes, origins)]).T
        return position, jacobian


def load_legs(urdf_xml, base_link='base_link'):
    """{'FL': LegChain, 'FR': ..., 'RL': ..., 'RR': ...}"""
    legs = {}
    for foot in FEET:
        chain = LegChain.from_urdf(urdf_xml, foot, base_link)
        legs[chain.name] = chain
    return legs
