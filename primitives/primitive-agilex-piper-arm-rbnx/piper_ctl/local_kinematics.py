"""Precompiled URDF transforms for nearby IK; never controls hardware."""
from xml.etree import ElementTree
import math
import numpy as np
from scipy.spatial.transform import Rotation


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


class LocalKinematics:
    def __init__(self, urdf, tip):
        tree = ElementTree.fromstring(urdf)
        parents = {j.find('child').get('link'): j for j in tree.findall('joint')}
        route = []
        while tip in parents:
            joint = parents[tip]
            route.append(joint)
            tip = joint.find('parent').get('link')
        self.route = []
        for joint in reversed(route):
            kind = joint.get('type')
            if kind not in ('fixed', 'revolute', 'continuous'):
                raise ValueError('Local IK supports only fixed and revolute chains')
            origin = joint.find('origin')
            xyz = [float(x) for x in origin.get('xyz', '0 0 0').split()] if origin is not None else [0.] * 3
            rpy = [float(x) for x in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.] * 3
            offset = np.eye(4)
            offset[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
            offset[:3, 3] = xyz
            axis_node = joint.find('axis')
            axis = np.array([float(x) for x in axis_node.get('xyz', '1 0 0').split()]) if axis_node is not None else np.array([1., 0., 0.])
            axis /= np.linalg.norm(axis)
            self.route.append((offset, kind != 'fixed', axis, skew(axis)))
        if sum(moving for _, moving, _, _ in self.route) != 6:
            raise ValueError('Expected six revolute joints')

    def evaluate(self, joints):
        transform = np.eye(4)
        origins, axes = [], []
        index = 0
        for offset, moving, axis, cross in self.route:
            transform = transform @ offset
            if moving:
                origins.append(transform[:3, 3].copy())
                axes.append(transform[:3, :3] @ axis)
                angle = float(joints[index])
                rotation = np.eye(3) + math.sin(angle) * cross + (1-math.cos(angle)) * (cross @ cross)
                transform[:3, :3] = transform[:3, :3] @ rotation
                index += 1
        axes = np.array(axes).T
        translation = np.cross(axes.T, transform[:3, 3] - np.array(origins)).T
        return transform, np.vstack((translation, axes))

    def residual_and_jacobian(self, joints, target):
        actual, geometric = self.evaluate(joints)
        error = Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).as_rotvec()
        theta = np.linalg.norm(error)
        cross = skew(error)
        coefficient = 1/12 + theta*theta/720 if theta < 1e-4 else (1-(theta/2)/math.tan(theta/2))/(theta*theta)
        inverse_left = np.eye(3) - .5*cross + coefficient*(cross @ cross)
        rotation_jac = inverse_left @ target[:3, :3].T @ geometric[3:]
        residual = np.r_[(actual[:3, 3]-target[:3, 3])/.01, error/np.deg2rad(5)]
        jacobian = np.vstack((geometric[:3]/.01, rotation_jac/np.deg2rad(5)))
        return residual, jacobian
