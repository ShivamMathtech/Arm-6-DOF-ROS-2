"""Dependency-free FK reference used by source-only verification."""

from __future__ import annotations

import math

OFFSETS = ((0.0, 0.0, 0.18), (0.0, 0.0, 0.24), (0.42, 0.0, 0.0),
           (0.36, 0.0, 0.0), (0.12, 0.0, 0.0), (0.10, 0.0, 0.0))
AXES = ((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (0.0, 1.0, 0.0),
        (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
TOOL = (0.10, 0.0, 0.0)


def identity():
    return [[1.0 if row == column else 0.0 for column in range(4)]
            for row in range(4)]


def multiply(left, right):
    return [[sum(left[row][k] * right[k][column] for k in range(4))
             for column in range(4)] for row in range(4)]


def translation(vector):
    matrix = identity()
    for index, value in enumerate(vector):
        matrix[index][3] = value
    return matrix


def rotation(axis, angle):
    x, y, z = axis
    cosine, sine, complement = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    matrix = identity()
    matrix[0][:3] = [cosine + x*x*complement, x*y*complement-z*sine,
                     x*z*complement+y*sine]
    matrix[1][:3] = [y*x*complement+z*sine, cosine+y*y*complement,
                     y*z*complement-x*sine]
    matrix[2][:3] = [z*x*complement-y*sine, z*y*complement+x*sine,
                     cosine+z*z*complement]
    return matrix


def forward(joints):
    if len(joints) != 6 or not all(math.isfinite(value) for value in joints):
        raise ValueError('Six finite joints are required')
    transform = identity()
    for offset, axis, angle in zip(OFFSETS, AXES, joints):
        transform = multiply(transform, translation(offset))
        transform = multiply(transform, rotation(axis, angle))
    return multiply(transform, translation(TOOL))
