#!/usr/bin/env python3
"""Independent numerical regression checks. Not a ROS or production C++ test."""
import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation, Slerp

rng = np.random.default_rng(726)
max_gain = max_post = 0.0
for m in (1, 6, 22, 23, 80, 500):
    for _ in range(20):
        q, _ = np.linalg.qr(rng.normal(size=(23, 23)))
        P = (q * np.geomspace(1e-4, 2.0, 23)) @ q.T
        H12 = rng.normal(size=(m, 12))
        H = np.pad(H12, ((0, 0), (0, 11)))
        r = rng.normal(size=m)
        R = 0.001
        L = np.linalg.cholesky(P)
        U = L[:12, :]
        S = H12.T @ H12 / R
        b = H12.T @ r / R
        A = np.eye(23) + U.T @ S @ U
        f = cho_factor(A)
        kh = L @ cho_solve(f, U.T @ b)
        kx = np.pad(L @ cho_solve(f, U.T @ S), ((0, 0), (0, 11)))
        post = L @ cho_solve(f, L.T)
        info = np.linalg.solve(P, np.eye(23)) + H.T @ H / R
        ref = np.linalg.solve(info, H.T / R)
        ref_post = np.linalg.solve(info, np.eye(23))
        for value, expected in ((kh, ref @ r), (kx, ref @ H)):
            err = np.linalg.norm(value - expected) / max(1e-15, np.linalg.norm(expected))
            max_gain = max(max_gain, err)
        max_post = max(max_post, np.linalg.norm(post-ref_post)/np.linalg.norm(ref_post))
        assert np.linalg.eigvalsh((post+post.T)/2).min() > 0
assert max_gain < 1e-8 and max_post < 1e-8
print(f'PASS whitened gain/posterior: 120 cases, relative errors {max_gain:.3e}, {max_post:.3e}')

def hat(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])

def jr(v):
    t = np.linalg.norm(v)
    V = hat(v)
    if t < 1e-6:
        return np.eye(3)-V/2+V@V/6
    return np.eye(3)-(1-np.cos(t))/t**2*V+(t-np.sin(t))/t**3*(V@V)

max_so3 = max_s2 = 0.0
h = 1e-6
for _ in range(200):
    d = rng.normal(size=3) * 0.4
    rot = Rotation.from_rotvec(d)
    num = np.column_stack([((rot.inv()*Rotation.from_rotvec(d+h*e)).as_rotvec() - (rot.inv()*Rotation.from_rotvec(d-h*e)).as_rotvec())/(2*h) for e in np.eye(3)])
    max_so3 = max(max_so3, np.max(np.abs(num-jr(d))))
    basis, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    B = basis[:, :2]
    g = basis[:, 2]*9.81
    u = rng.normal(size=2)*0.3
    bu = B@u
    rot = Rotation.from_rotvec(bu)
    expected = -rot.as_matrix()@hat(g)@jr(bu)@B
    num = np.column_stack([(Rotation.from_rotvec(B@(u+h*e)).apply(g)-Rotation.from_rotvec(B@(u-h*e)).apply(g))/(2*h) for e in np.eye(2)])
    max_s2 = max(max_s2, np.max(np.abs(num-expected)))
assert max_so3 < 1e-7 and max_s2 < 1e-6
print(f'PASS right SO(3) and S2 embedding derivatives: 200 cases, absolute errors {max_so3:.3e}, {max_s2:.3e}')

for _ in range(200):
    ts = np.linspace(0, 0.1, 21)
    begin, end = sorted(rng.uniform(0, 0.1, size=2))
    a0, a1 = rng.normal(size=2)
    integral = duration = 0.0
    for t0, t1 in zip(ts[:-1], ts[1:]):
        a, b = max(begin, t0), min(end, t1)
        if b <= a:
            continue
        alpha = ((a-t0)+(b-t0))/(2*(t1-t0))
        integral += (b-a)*((1-alpha)*(a0+a1*t0)+alpha*(a0+a1*t1))
        duration += b-a
    assert abs(duration-(end-begin)) < 1e-14
    assert abs(integral-(a0*(end-begin)+0.5*a1*(end**2-begin**2))) < 1e-14
print('PASS clipped linear IMU integration: 200 cases')

knots = np.linspace(0, 0.1, 21)
w = np.array([0.4, -0.3, 0.8])
v = np.array([0.5, 0.2, -0.1])
Ri = Rotation.from_rotvec(knots[:,None]*w)
Ril = Rotation.from_rotvec([0.1, 0.2, -0.1])
til = np.array([-0.011, -0.02329, 0.04412])
world = np.array([2., 1., -0.5])
pts = np.sort(np.r_[knots, rng.uniform(0, 0.1, size=1000)])
end_p = Ril.inv().apply(Ri[-1].inv().apply(world-v*knots[-1])-til)
k = len(knots)-1
max_deskew = 0.0
for t in pts[::-1]:
    while k>1 and t<knots[k-1]:
        k-=1
    alpha = (t-knots[k-1])/(knots[k]-knots[k-1])
    interp = Slerp(knots[k-1:k+1], Ri[k-1:k+1])(t)
    p = (1-alpha)*v*knots[k-1]+alpha*v*knots[k]
    measured = Ril.inv().apply(Rotation.from_rotvec(w*t).inv().apply(world-v*t)-til)
    corrected = Ril.inv().apply(Ri[-1].inv().apply(interp.apply(Ril.apply(measured)+til)+p-v*knots[-1])-til)
    max_deskew = max(max_deskew, np.linalg.norm(corrected-end_p))
assert max_deskew < 1e-12
print(f'PASS deskew endpoints and ordered traversal: {len(pts)} points, max error {max_deskew:.3e} m')
