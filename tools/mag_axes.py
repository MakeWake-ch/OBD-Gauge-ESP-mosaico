#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Find the BMM150 -> BMI270 axis mapping from a MAGDIAG log (bring-up tool).

The Earth field is fixed in the world, so in the IMU frame it obeys
dm/dt = -w x m (w = gyro rate). The magnetometer reads m_mag = P m_imu + b,
with P a signed axis permutation and b the hard-iron offset of the board
magnets. For each of the 48 candidate P, the offset is solved by least squares
and the residual of the kinematic equation is compared: the true P explains
the data, the others do not. Needs rotations about several axes.

    python tools/mag_axes.py magdiag.log [sensor_index 0|1]
"""

import itertools
import math
import sys


def parse(path, sensor):
    rows = []
    for line in open(path, encoding="utf-8-sig", errors="replace"):
        parts = line.split()
        if "MAGDIAG" not in parts:
            continue
        f = parts[parts.index("MAGDIAG") + 1:]
        if len(f) != 14 or f[0] == "init" or f[1] != "1":
            continue
        t = int(f[0]) / 1000.0
        m = [float(v) for v in f[2 + 3 * sensor:5 + 3 * sensor]]
        if -32768.0 in m:
            continue  # overflow
        g = [math.radians(float(v)) for v in f[8:11]]
        rows.append((t, m, g))
    return rows


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def skew(w):
    return [[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]]


def solve3(a, y):
    """Gaussian elimination for a 3x3 system."""
    m = [row[:] + [y[i]] for i, row in enumerate(a)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        if abs(m[c][c]) < 1e-12:
            return None
        for r in range(3):
            if r != c:
                k = m[r][c] / m[c][c]
                m[r] = [m[r][i] - k * m[c][i] for i in range(4)]
    return [m[i][3] / m[i][i] for i in range(3)]


def candidates():
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            p = [[0] * 3 for _ in range(3)]
            for row, (col, s) in enumerate(zip(perm, signs)):
                p[row][col] = s  # m_mag[row] = s * m_imu[col]
            det = (p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1])
                   - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0])
                   + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]))
            yield p, det


def mat_t_vec(p, v):  # P^T v
    return [sum(p[r][c] * v[r] for r in range(3)) for c in range(3)]


def samples(rows, min_rate):
    out = []
    for k in range(1, len(rows) - 1):
        t0, m0, _ = rows[k - 1]
        t1, m1, g1 = rows[k]
        t2, m2, g2 = rows[k + 1]
        dt = t2 - t0
        if not 0.1 < dt < 0.4:
            continue
        w = [(g1[i] + g2[i]) / 2 for i in range(3)]
        if math.sqrt(sum(x * x for x in w)) < math.radians(min_rate):
            continue
        dm = [(m2[i] - m0[i]) / dt for i in range(3)]
        out.append((m1, dm, w))
    return out


def evaluate(p, data):
    # Unknown u = P^T b: residual r = P^T dm + w x (P^T m) - [w]x u
    ata = [[0.0] * 3 for _ in range(3)]
    aty = [0.0] * 3
    eqs = []
    for m, dm, w in data:
        y = [a + b for a, b in zip(mat_t_vec(p, dm), cross(w, mat_t_vec(p, m)))]
        a = skew(w)
        eqs.append((a, y))
        for i in range(3):
            for j in range(3):
                ata[i][j] += sum(a[k][i] * a[k][j] for k in range(3))
            aty[i] += sum(a[k][i] * y[k] for k in range(3))
    u = solve3(ata, aty)
    if u is None:
        return float("inf"), None
    sse = 0.0
    for a, y in eqs:
        for k in range(3):
            r = y[k] - sum(a[k][j] * u[j] for j in range(3))
            sse += r * r
    return math.sqrt(sse / (3 * len(eqs))), u


def main():
    path = sys.argv[1]
    sensor = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    rows = parse(path, sensor)
    data = samples(rows, 8.0)
    print(f"{len(rows)} samples, {len(data)} with rotation > 8 deg/s")
    if len(data) < 30:
        print("not enough rotation in the log")
        return 1
    axes = "xyz"
    results = []
    for p, det in candidates():
        rms, u = evaluate(p, data)
        results.append((rms, p, det, u))
    results.sort(key=lambda r: r[0])
    for rms, p, det, u in results[:5]:
        desc = ", ".join(
            f"mag.{axes[r]} = {'+' if p[r][c] > 0 else '-'}imu.{axes[c]}"
            for r in range(3) for c in range(3) if p[r][c])
        print(f"rms {rms:7.2f} uT/s  det {det:+d}  {desc}")
    best = results[0]
    # World field magnitude implied by the best mapping (Earth: ~48 uT in Switzerland).
    p, u = best[1], best[3]
    norms = []
    for _, m, _ in rows:
        mi = [a - b for a, b in zip(mat_t_vec(p, m), u)]
        norms.append(math.sqrt(sum(x * x for x in mi)))
    norms.sort()
    print(f"hard-iron (imu frame) = {[round(x, 1) for x in u]} uT; "
          f"|field| median {norms[len(norms) // 2]:.1f} uT")
    print(f"best/second residual ratio: {results[1][0] / best[0]:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
