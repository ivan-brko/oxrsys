# SPDX-License-Identifier: MPL-2.0
"""The path and the pose correction written a second time, from paths/standard-v1.json and the design: rotation matrices
and Python's sin and cos, nothing taken from lab_motion.h."""
import json
import math
from pathlib import Path

PATH = json.loads((Path(__file__).parent / "contract/standard-v1.json").read_text())
AXES = {"x": 0, "y": 1, "z": 2}


def product(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def turn(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def transposed(m):
    return [list(row) for row in zip(*m)]


def about(axis, degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
            "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]


def matrix(q):
    x, y, z, w = (v / math.sqrt(sum(k * k for k in q)) for v in q)
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def pose(seven):
    """x y z qx qy qz qw -> (rotation matrix, position)"""
    return matrix(seven[3:7]), list(seven[:3])


def submitted(r, h, p):
    """S = R x inverse(H) x P"""
    back = transposed(h[0])
    local = product(back, p[0]), turn(back, [a - b for a, b in zip(p[1], h[1])])
    return product(r[0], local[0]), [a + b for a, b in zip(turn(r[0], local[1]), r[1])]


def seen_by_compositor(r, s):
    """inverse(R) x S, the correction that the compositor applies"""
    return submitted((about("x", 0), [0, 0, 0]), r, s)


def difference(a, b):
    """Signed degrees about x, y, z and metres along x, y, z that lead from b to a."""
    d = product(a[0], transposed(b[0]))
    return [math.degrees((d[2][1] - d[1][2]) / 2), math.degrees((d[0][2] - d[2][0]) / 2),
            math.degrees((d[1][0] - d[0][1]) / 2)], [u - v for u, v in zip(a[1], b[1])]


def step(u):
    u = min(max(u, 0.0), 1.0)
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def moves(channel, p):
    total = 0.0
    for m in PATH["moves"]:
        if m["channel"] == channel:
            for i in range(m["count"]):
                total += (-1)**i * m["delta"] * step((p - m["start_s"] - i * m["every_s"]) / m["move_s"])
    return total


def sway(body, axis, t):
    size = PATH["sway_rms"]["head" if body == 0 else "hand"]
    unit = "m" if axis < 3 else "deg"
    c, total = 6 * body + axis, 0.0
    for s in range(6):
        band = "drift" if s < 3 else "tremor"
        cycles = PATH["sines"][band + "_cycles"][s % 3]
        phase = (37 + 173 * c + 389 * s + 61 * c * s) % 997
        turns = math.fmod(cycles * (t % PATH["period_s"]) / PATH["period_s"], 1) + phase / 997
        total += size[f"{band}_{unit}"] * PATH["sines"]["amplitude"] * math.sin(2 * math.pi * turns)
    return total * step(t / PATH["sines"]["fade_in_s"])


def path(body, t):
    """Body 0 head, 1 left hand, 2 right hand, at t seconds of path time -> (rotation matrix, position)"""
    t = max(t, 0.0)
    p = t % PATH["period_s"]
    side = {0: "head_x_m", 2: "right_hand_x_m"}.get(body)
    yaw = sway(body, 4, t) + (moves("head_yaw_deg", p) if body == 0 else 0)
    roll = sway(body, 5, t) + (moves("right_hand_roll_deg", p) if body == 2 else 0)
    rotation = product(product(about("y", yaw), about("x", sway(body, 3, t))), about("z", roll))
    rest = PATH["rest"][("neck", "left_hand", "right_hand")[body]]
    position = [rest[i] + sway(body, i, t) for i in range(3)]
    position[0] += moves(side, p) if side else 0
    if body == 0:
        position = [a + b for a, b in zip(position, turn(rotation, PATH["rest"]["neck_to_head"]))]
    return rotation, position


def speeds(body, t, offset=None):
    """Metres and radians per second, from the difference of two poses 0.2 ms apart."""
    h = 1e-4
    a, b = path(body, t - h), path(body, t + h)
    degrees, metres = difference(b, a)
    return [v / (2 * h) for v in metres], [math.radians(v) / (2 * h) for v in degrees]
