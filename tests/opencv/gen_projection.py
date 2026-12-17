"""Random projection cases with exact reference values (issue #3).

Run from the repository root with
`uvx --with opencv-python-headless --with mpmath python tests/opencv/gen_projection.py > tests/opencv/projection.csv`.

Two sets:
- "issue": parameters as in jerry73204's harness (camera-frame points from
  a random pose, fx/fy 0.1..2, cx/cy +-1000, all 5 coefficients +-0.5).
- "realistic": points in front of the camera inside a 90 degree field of
  view, fx/fy 300..3000, cx/cy 0..2000, modest distortion.

The exact values are computed with 50 significant digits. Columns: set, fx, fy, cx, cy, k1, k2, p1, p2, k3, X, Y, Z, u_cv, v_cv,
u_exact, v_exact.
"""

import sys

import cv2
import mpmath
import numpy as np

mpmath.mp.dps = 50
rng = np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 0)
N = int(sys.argv[2]) if len(sys.argv) > 2 else 100


def exact(fx, fy, cx, cy, d, X, Y, Z):
    k1, k2, p1, p2, k3 = (mpmath.mpf(float(v)) for v in d)
    X, Y, Z = (mpmath.mpf(float(v)) for v in (X, Y, Z))
    x, y = X / Z, Y / Z
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2**2 + k3 * r2**3
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return float(xd * fx + cx), float(yd * fy + cy)


def case(kind):
    if kind == "issue":
        fx, fy = rng.uniform(0.1, 2, 2)
        cx, cy = rng.uniform(-1000, 1000, 2)
        d = rng.uniform(-0.5, 0.5, 5)
        rvec = rng.uniform(-np.pi, np.pi, 3)
        R, _ = cv2.Rodrigues(rvec)
        t = rng.uniform(-0.1, 0.1, 3)
        P = R @ rng.uniform(-10, 10, 3) + t
    else:
        fx, fy = rng.uniform(300, 3000, 2)
        cx, cy = rng.uniform(0, 2000, 2)
        d = rng.uniform([-0.5, -0.3, -0.01, -0.01, -0.2], [0.5, 0.3, 0.01, 0.01, 0.2])
        z = rng.uniform(0.1, 100)
        x, y = rng.uniform(-1, 1, 2)  # within 45 degrees of the axis
        P = np.array([x * z, y * z, z])
    return fx, fy, cx, cy, d, P


print("set,fx,fy,cx,cy,k1,k2,p1,p2,k3,X,Y,Z,u_cv,v_cv,u_exact,v_exact")
for kind in ["issue", "realistic"]:
    for _ in range(N):
        fx, fy, cx, cy, d, P = case(kind)
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
        (u, v), = cv2.projectPoints(P.reshape(1, 3), np.zeros(3), np.zeros(3), K, d)[0].reshape(-1, 2)
        ue, ve = exact(fx, fy, cx, cy, d, *P)
        vals = [fx, fy, cx, cy, *d, *P, u, v, ue, ve]
        print(kind + "," + ",".join(repr(float(x)) for x in vals))
