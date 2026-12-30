"""Rotation and IAF matrix conversions.

XAF quaternions are (x, y, z, w) with Z up. The editor and IAF files use
Y and Z exchanged. An IAF record is a row-major 3x4 matrix (n11..n34).
"""
import math


def normalize_quat(q):
    values = [float(v) for v in q]
    length = math.hypot(*values) or 1.0
    return [v / length for v in values]


def _swap_yz(v):
    return [v[0], v[2], v[1], *v[3:]]


def xaf_to_editor_quat(q):
    return _swap_yz(normalize_quat(q))


def editor_to_xaf_quat(q):
    return _swap_yz(normalize_quat(q))


def _rotation_rows(q):
    """3x3 rotation matrix of a quaternion; all zeros gives identity."""
    if not any(q):
        return [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    x, y, z, w = normalize_quat(q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def iaf_matrix_from_xaf(quaternion, translation):
    rows = _rotation_rows(_swap_yz([float(v) for v in quaternion]))
    offsets = _swap_yz([float(v) for v in translation])
    return [value for row, offset in zip(rows, offsets) for value in (*row, offset)]


def quat_from_rotation_rows(rows):
    """Quaternion of a rotation matrix, solved from its largest component."""
    (a, b, c), (d, e, f), (g, h, i) = rows
    squares = [1 + a - e - i, 1 - a + e - i, 1 - a - e + i, 1 + a + e + i]
    # For each pivot: the products 4 * pivot * (x, y, z, w).
    products = [
        [squares[0], b + d, c + g, h - f],
        [b + d, squares[1], f + h, c - g],
        [c + g, f + h, squares[2], d - b],
        [h - f, c - g, d - b, squares[3]],
    ]
    trace = a + e + i
    pivot = 3 if trace > 0 else max(range(3), key=lambda n: (a, e, i)[n])
    return normalize_quat(products[pivot])


def xaf_transform_from_iaf(values):
    """Return (translation, quaternion) in XAF axes from 12 IAF values."""
    if len(values) != 12:
        raise ValueError("An IAF skeleton record must contain n11 through n34")
    rows = [values[n:n + 3] for n in (0, 4, 8)]
    translation = _swap_yz([values[3], values[7], values[11]])
    return translation, _swap_yz(quat_from_rotation_rows(rows))
