"""2D electrostatic cross-section solver for the LNA board's RF lines (finite volume, matrix-free CG, numpy only).

    python gcpw_fd2d.py                 all cases (about 4 minutes)
    python gcpw_fd2d.py "0.30/0.30"     cases whose name contains the text

Z0 = 1 / (c * sqrt(C * C0)); C with the dielectrics, C0 with everything air (energy method). Stackup
JLC04161H-7628: L1 over L2 through 0.2104 mm 7628 (er 4.4), 35 um copper; solder mask modelled as 25 um over
the substrate and 15 um over copper (er 3.8). Checked against Hammerstad-Jensen on a plain microstrip
(48.9 vs 48.3 ohm). Result: GCPW 0.30/0.30 with mask 51.4 ohm (51.9 in a box twice the size).
"""
import numpy as np, sys, time

E0 = 8.854187817e-12
C_LIGHT = 299792458.0


def solve(eps, fixed, val, tol=1e-7, maxit=200000):
    """eps: (ny, nx) cell permittivities; fixed/val: (ny+1, nx+1) node masks and values. Returns phi."""
    ch = np.zeros((eps.shape[0] + 1, eps.shape[1]))          # horizontal edges (node j,i)-(j,i+1)
    ch[1:-1] = (eps[:-1] + eps[1:]) / 2; ch[0] = eps[0] / 2; ch[-1] = eps[-1] / 2
    cv = np.zeros((eps.shape[0], eps.shape[1] + 1))          # vertical edges (node j,i)-(j+1,i)
    cv[:, 1:-1] = (eps[:, :-1] + eps[:, 1:]) / 2; cv[:, 0] = eps[:, 0] / 2; cv[:, -1] = eps[:, -1] / 2
    free = ~fixed

    def L(p):
        out = np.zeros_like(p)
        d = p[:, :-1] - p[:, 1:]
        f = ch * d
        out[:, :-1] += f; out[:, 1:] -= f
        d = p[:-1, :] - p[1:, :]
        f = cv * d
        out[:-1, :] += f; out[1:, :] -= f
        return out

    phi = np.where(fixed, val, 0.0)
    r = -L(phi); r[fixed] = 0
    p = r.copy(); rs = (r * r).sum(); r0 = np.sqrt(rs)
    for it in range(maxit):
        Ap = L(p); Ap[fixed] = 0
        a = rs / (p * Ap).sum()
        phi += a * p
        r -= a * Ap
        rn = (r * r).sum()
        if np.sqrt(rn) < tol * r0:
            break
        p = r + (rn / rs) * p; rs = rn
    energy = (ch * (phi[:, :-1] - phi[:, 1:]) ** 2).sum() + (cv * (phi[:-1, :] - phi[1:, :]) ** 2).sum()
    return phi, energy * E0, it


def cross_section(w, g, layers, t=0.035, mask_sub=0.0, mask_cu=0.0, er_mask=3.8, coplanar=True,
                  dx=0.005, half_w=1.6, top=1.0):
    """layers: [(thickness, er), ...] from the ground plane up to the top copper. Returns Z0, eeff."""
    snap = lambda v: round(v / dx) * dx             # every boundary on a grid line: no air sliver under the copper
    layers = [(snap(th), er) for th, er in layers]
    t, mask_sub, mask_cu = snap(t), snap(mask_sub), snap(mask_cu)
    h = sum(l[0] for l in layers)
    nx = int(round(2 * half_w / dx)); ny = int(round((h + top) / dx))
    xs = (np.arange(nx) + 0.5) * dx - half_w          # cell centres
    ys = (np.arange(ny) + 0.5) * dx
    X, Y = np.meshgrid(xs, ys)
    eps = np.ones((ny, nx))
    y0 = 0.0
    for th, er in layers:
        eps[(Y >= y0) & (Y < y0 + th)] = er
        y0 += th
    in_gap = (np.abs(X) > w / 2) & (np.abs(X) < w / 2 + g) if coplanar else (np.abs(X) > w / 2)
    if mask_sub > 0:
        eps[in_gap & (Y >= h) & (Y < h + mask_sub)] = er_mask
    if mask_cu > 0:
        on_cu = (np.abs(X) <= w / 2) | ((np.abs(X) >= w / 2 + g) if coplanar else False)
        eps[on_cu & (Y >= h + t) & (Y < h + t + mask_cu)] = er_mask
    xn = np.arange(nx + 1) * dx - half_w
    yn = np.arange(ny + 1) * dx
    XN, YN = np.meshgrid(xn, yn)
    eps_fp = 1e-9
    trace = (np.abs(XN) <= w / 2 + eps_fp) & (YN >= h - eps_fp) & (YN <= h + t + eps_fp)
    gnd = (YN <= eps_fp) | (YN >= YN.max() - eps_fp) | (np.abs(XN) >= half_w - eps_fp)
    if coplanar:
        gnd |= (np.abs(XN) >= w / 2 + g - eps_fp) & (YN >= h - eps_fp) & (YN <= h + t + eps_fp)
    fixed = trace | gnd
    val = np.where(trace, 1.0, 0.0)
    _, C, it1 = solve(eps, fixed, val)
    _, C0, it2 = solve(np.ones_like(eps), fixed, val)
    return 1 / (C_LIGHT * np.sqrt(C * C0)), C / C0, (it1, it2)


if __name__ == "__main__":
    PP = [(0.2104, 4.4)]                       # JLC04161H-7628: L1 over L2 through one 7628 prepreg
    t0 = time.time()
    cases = [
        ("check: microstrip 0.38, no mask (HJ 48.3)", dict(w=0.38, g=0, layers=PP, coplanar=False, half_w=2.5, top=2.0)),
        ("GCPW 0.30/0.30, no mask", dict(w=0.30, g=0.30, layers=PP)),
        ("GCPW 0.30/0.30, mask", dict(w=0.30, g=0.30, layers=PP, mask_sub=0.025, mask_cu=0.015)),
        ("GCPW 0.30/0.30, mask, box x2", dict(w=0.30, g=0.30, layers=PP, mask_sub=0.025, mask_cu=0.015, half_w=3.2, top=2.0)),
        ("GCPW 0.30/0.30, t=0 (formula check)", dict(w=0.30, g=0.30, layers=PP, t=0.0)),
        ("GCPW 0.38/0.20, mask (old design)", dict(w=0.38, g=0.20, layers=PP, mask_sub=0.025, mask_cu=0.015)),
        ("GCPW 0.20/0.30, mask (necks)", dict(w=0.20, g=0.30, layers=PP, mask_sub=0.025, mask_cu=0.015)),
        ("GCPW 0.30/1.00, mask (into the SMA)", dict(w=0.30, g=1.00, layers=PP, mask_sub=0.025, mask_cu=0.015, half_w=2.5, top=1.5)),
        ("FEED over the In1 void (ref In2), mask", dict(w=0.30, g=1.8, layers=[(1.065, 4.6), (0.2256, 4.4)],
                                                      mask_sub=0.025, mask_cu=0.015, dx=0.01, half_w=4.0, top=3.0)),
    ]
    which = sys.argv[1:] or [c[0] for c in cases]
    for name, kw in cases:
        if name not in which and not any(w in name for w in which):
            continue
        z, ee, its = cross_section(**kw)
        print("%-42s Z0 = %5.1f ohm  eeff = %.2f   (CG its %s, %.0f s)" % (name, z, ee, its, time.time() - t0))
        sys.stdout.flush()
