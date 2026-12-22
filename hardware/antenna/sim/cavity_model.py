#!/usr/bin/env python3
"""
Cavity-model design tool for a single-probe-fed, corner-truncated RHCP patch.

Target: GLONASS L1 FDMA, centre 1601.7 MHz (1597.55-1605.89 MHz occupied).
Substrate: Rogers RO4350B, 1.524 mm (60 mil), design er 3.66, tan_d 0.0037, 1 oz Cu.

Method
------
* Magnetic-wall cavity on the *effective* patch outline (physical outline grown by
  the Hammerstad fringing extension dL), filled with er_eff.
* Eigenmodes of the Neumann Helmholtz problem are solved numerically by finite
  differences on the actual truncated-corner shape, so the mode splitting caused
  by the truncation is computed rather than assumed from DS/S = 1/(2Q).
* Input impedance: modal expansion (TM00 + the two split dominant modes) plus the
  analytic probe reactance for the evanescent higher-order modes.
* Broadside far field of each mode ~ -integral(grad psi) dS (equivalent magnetic
  current on the magnetic wall), combined with the modal amplitudes -> E_x, E_y ->
  RHCP/LHCP (IEEE, exp(+jwt), propagation +z), axial ratio.

Coordinates: patch centred at origin, viewed from the radiating (+z) side.
Feed on +x axis at distance d from centre. Truncated corners: (+x,-y) and (-x,+y) -> RHCP.

This is a first-order design model (accuracy roughly +/-1 % in frequency, Q from
Jackson's closed forms). Use it to land in the right neighbourhood, then confirm in
openEMS (patch_openems.py) and finally trim on the NanoVNA.
"""
import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla
import json, os

C0 = 299_792_458.0
ETA0 = 376.730
MU0 = 4e-7 * np.pi

# ---------------- substrate / design constants ----------------
ER = 3.66          # RO4350B design Dk (Rogers recommends 3.66 for design)
TAND = 0.0037      # at ~2.5 GHz
H = 1.524e-3       # m
SIGMA_CU = 5.8e7
PROBE_R = 0.65e-3  # 1.3 mm dia feed pin (fits SMA-pin-sized hole / 1.3 mm brass rod)
F_TARGET = 1601.72e6
BAND = (1597.55e6, 1605.89e6)


def eps_eff(w):
    return (ER + 1) / 2 + (ER - 1) / 2 / np.sqrt(1 + 12 * H / w)


def delta_l(w):
    ee = eps_eff(w)
    return 0.412 * H * (ee + 0.3) * (w / H + 0.264) / ((ee - 0.258) * (w / H + 0.8))


def q_factors(f):
    """Jackson & Alexopoulos closed-form Q's for a thin square-ish patch."""
    lam0 = C0 / f
    n = np.sqrt(ER)
    c1 = 1 - 1 / n**2 + 2 / (5 * n**4)
    p = 1.0  # ~1 for W ~ L ~ lambda_d/2
    q_rad = 3 * ER * lam0 / (16 * p * c1 * H)
    q_d = 1 / TAND
    q_c = H * np.sqrt(np.pi * f * MU0 * SIGMA_CU)
    q_tot = 1 / (1 / q_rad + 1 / q_d + 1 / q_c)
    return q_tot, q_rad, q_d, q_c


def solve_modes(a, c, grid=0.2e-3, nmodes=3):
    """Neumann eigenmodes on the effective truncated-corner square.

    a : physical side length (m); c : truncation leg length (m).
    Returns k^2 (in the er_eff medium-free sense, i.e. pure Laplacian eigenvalues),
    mode shapes on grid, and grid coordinates.
    """
    dl = delta_l(a)
    ae = a + 2 * dl
    ce = c  # leg length of the cut on the effective outline (cut line moves out with the edges)
    n = int(np.ceil(ae / grid))
    hgrid = ae / n
    xs = (np.arange(n) + 0.5) * hgrid - ae / 2
    X, Y = np.meshgrid(xs, xs, indexing="ij")
    half = ae / 2
    # corner cut on the (+x,-y) and (-x,+y) corners -> RHCP with a +x feed
    # (the (+x,+y)/(-x,-y) pair gives LHCP; verified by this model and the openEMS run)
    cut_a = (X - Y) > (2 * half - ce)
    cut_b = (-X + Y) > (2 * half - ce)
    mask = ~(cut_a | cut_b)
    idx = -np.ones(mask.shape, dtype=int)
    idx[mask] = np.arange(mask.sum())
    N = mask.sum()
    rows, cols, vals = [], [], []
    diag = np.zeros(N)
    I, J = np.nonzero(mask)
    for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        I2, J2 = I + di, J + dj
        ok = (I2 >= 0) & (I2 < n) & (J2 >= 0) & (J2 < n)
        ok[ok] &= mask[I2[ok], J2[ok]]
        a_i = idx[I[ok], J[ok]]
        b_i = idx[I2[ok], J2[ok]]
        rows.append(a_i); cols.append(b_i); vals.append(-np.ones(ok.sum()))
        np.add.at(diag, a_i, 1.0)
    rows.append(np.arange(N)); cols.append(np.arange(N)); vals.append(diag)
    L = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                      shape=(N, N)) / hgrid**2
    # shift-invert near the expected dominant eigenvalue (pi/ae)^2
    sigma = 0.8 * (np.pi / ae) ** 2
    w, v = spla.eigsh(L, k=nmodes + 1, sigma=sigma, which="LM")
    order = np.argsort(w)
    w, v = w[order], v[:, order]
    # drop TM00 (eigenvalue ~0) if it was captured; keep 2 dominant
    keep = [i for i in range(len(w)) if w[i] > 0.1 * (np.pi / ae) ** 2][:2]
    modes = []
    for i in keep:
        psi = np.zeros(mask.shape)
        psi[mask] = v[:, i]
        modes.append((w[i], psi))
    return modes, X, Y, mask, hgrid, ae


def analyse(a, c, d, freqs, grid=0.2e-3, modes_cache=None):
    if modes_cache is None:
        modes_cache = solve_modes(a, c, grid)
    modes, X, Y, mask, hgrid, ae = modes_cache
    ee = eps_eff(a)
    q_tot, q_rad, _, _ = q_factors(F_TARGET)
    eff_rad = q_tot / q_rad
    dA = hgrid**2
    # feed sample (nearest cell), averaged over probe footprint for the modal coupling
    rr = np.hypot(X - d, Y)
    pmask = (rr <= max(PROBE_R, hgrid)) & mask
    area = mask.sum() * dA

    Z = np.zeros(len(freqs), complex)
    Ex = np.zeros(len(freqs), complex)
    Ey = np.zeros(len(freqs), complex)
    for i, f in enumerate(freqs):
        w = 2 * np.pi * f
        k0 = w / C0
        keff2 = k0**2 * ee * (1 - 1j / q_tot)
        # TM00 (static) term: psi = 1/sqrt(area) normalised
        z = 1j * w * MU0 * H * (1 / area) / (0 - keff2)
        ex = ey = 0j
        for k2, psi in modes:
            norm = np.sum(psi**2) * dA
            psi_p = psi[pmask].mean()
            coef = 1j * w * MU0 * H / (norm * (k2 - keff2))
            z += coef * psi_p**2
            amp = coef * psi_p  # modal field amplitude per unit feed current
            gx, gy = np.gradient(psi, hgrid, hgrid)
            ex += -amp * np.sum(gx[mask]) * dA
            ey += -amp * np.sum(gy[mask]) * dA
        # probe reactance (higher-order evanescent modes), Harrington
        xp = ETA0 * k0 * H / (2 * np.pi) * np.log(2 / (1.781 * k0 * np.sqrt(ER) * PROBE_R))
        Z[i] = z + 1j * xp
        Ex[i], Ey[i] = ex, ey
    Er = (Ex + 1j * Ey) / np.sqrt(2)   # RHCP, IEEE, exp(+jwt), +z propagation
    El = (Ex - 1j * Ey) / np.sqrt(2)
    ar = (np.abs(Er) + np.abs(El)) / np.maximum(np.abs(np.abs(Er) - np.abs(El)), 1e-30)
    s11 = (Z - 50) / (Z + 50)
    xpd = 20 * np.log10(np.abs(Er) / np.maximum(np.abs(El), 1e-30))
    # realised RHCP gain (relative): |E_R|^2 per accepted power x (1-|S11|^2)
    g = np.abs(Er)**2 / np.real(Z) * (1 - np.abs(s11)**2)
    i0 = np.argmin(np.abs(np.asarray(freqs) - F_TARGET))
    g_rel = 10 * np.log10(g / g[i0])
    return dict(Z=Z, s11=s11, ar_db=20 * np.log10(ar), xpd_db=xpd, g_rhcp_rel=g_rel,
                f_modes=[np.sqrt(k2 / ee) * C0 / (2 * np.pi) for k2, _ in modes],
                eff_rad=eff_rad, q=q_tot)


def mode_orientation(modes_cache):
    """Report which diagonal each split mode is polarised along."""
    modes, X, Y, mask, hgrid, ae = modes_cache
    out = []
    for k2, psi in modes:
        gx, gy = np.gradient(psi, hgrid, hgrid)
        vx, vy = np.sum(gx[mask]), np.sum(gy[mask])
        ang = np.degrees(np.arctan2(vy, vx)) % 180
        out.append(ang)
    return out


def optimise():
    fband = np.linspace(1570e6, 1630e6, 241)
    best = None
    results = []
    for c in np.arange(3.0e-3, 6.01e-3, 0.25e-3):
        # pick side so that geometric-mean of the two mode frequencies hits target
        a_lo, a_hi = 46e-3, 51e-3
        for _ in range(18):
            a = 0.5 * (a_lo + a_hi)
            mc = solve_modes(a, c)
            fm = analyse(a, c, 8e-3, [F_TARGET], modes_cache=mc)["f_modes"]
            fc = np.sqrt(fm[0] * fm[1])
            if fc > F_TARGET:
                a_lo = a
            else:
                a_hi = a
        mc = solve_modes(a, c)
        for d in np.arange(6e-3, 14.01e-3, 0.25e-3):
            r = analyse(a, c, d, fband, modes_cache=mc)
            i0 = np.argmin(np.abs(fband - F_TARGET))
            inb = (fband >= BAND[0]) & (fband <= BAND[1])
            s11_db = 20 * np.log10(np.abs(r["s11"]))
            score = max(r["ar_db"][inb].max(), 0) + max(s11_db[inb].max() + 15, 0) * 0.5
            rec = dict(a=a, c=c, d=d, ar_c=r["ar_db"][i0], ar_max=r["ar_db"][inb].max(),
                       s11_c=s11_db[i0], s11_max=s11_db[inb].max(), score=score,
                       f1=r["f_modes"][0], f2=r["f_modes"][1])
            results.append(rec)
            if best is None or score < best["score"]:
                best = rec
    return best, results


if __name__ == "__main__":
    outdir = os.path.dirname(os.path.abspath(__file__))
    q_tot, q_rad, q_d, q_c = q_factors(F_TARGET)
    print(f"Q_total {q_tot:.1f}  Q_rad {q_rad:.1f}  Q_d {q_d:.0f}  Q_c {q_c:.0f}  "
          f"rad. efficiency {100*q_tot/q_rad:.0f} %")
    best, results = optimise()
    print("Best:", {k: (round(v * 1e3, 2) if k in ('a', 'c', 'd') else round(v, 3)) for k, v in best.items()})
    json.dump(dict(best=best, q=dict(total=q_tot, rad=q_rad, d=q_d, c=q_c)),
              open(os.path.join(outdir, "cavity_best.json"), "w"), indent=2)

    # ---- plots for the best design ----
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    a, c, d = best["a"], best["c"], best["d"]
    mc = solve_modes(a, c, grid=0.1e-3)
    ori = mode_orientation(mc)
    fband = np.linspace(1550e6, 1650e6, 401)
    r = analyse(a, c, d, fband, grid=0.1e-3, modes_cache=mc)
    print(f"Refined grid: mode f = {[round(x/1e6,2) for x in r['f_modes']]} MHz, "
          f"polarised along {[round(x,1) for x in ori]} deg")
    i0 = np.argmin(np.abs(fband - F_TARGET))
    print(f"@1601.7 MHz: Z = {r['Z'][i0]:.1f} ohm, S11 = {20*np.log10(abs(r['s11'][i0])):.1f} dB, "
          f"AR = {r['ar_db'][i0]:.2f} dB, RHCP/LHCP = {r['xpd_db'][i0]:.1f} dB")
    sense = "RHCP" if r["xpd_db"][i0] > 0 else "LHCP"
    print("Sense with (+x,-y)/(-x,+y) truncation and +x feed:", sense)
    j = np.argmin(np.abs(fband - 1575.42e6))
    print(f"@1575.42 MHz (GPS L1): S11 = {20*np.log10(abs(r['s11'][j])):.1f} dB, "
          f"mismatch loss {-10*np.log10(max(1-abs(r['s11'][j])**2,1e-9)):.1f} dB, AR {r['ar_db'][j]:.1f} dB, "
          f"realised RHCP gain {r['g_rhcp_rel'][j]:.1f} dB rel. to 1601.7 MHz")

    fig, ax = plt.subplots(4, 1, figsize=(7, 11), sharex=True)
    fm = fband / 1e6
    ax[0].plot(fm, 20 * np.log10(np.abs(r["s11"])))
    ax[0].set_ylabel("|S11| (dB)"); ax[0].set_ylim(-35, 0)
    ax[1].plot(fm, r["ar_db"]); ax[1].set_ylabel("Axial ratio (dB)"); ax[1].set_ylim(0, 20)
    ax[2].plot(fm, r["xpd_db"]); ax[2].set_ylabel("RHCP/LHCP (dB)")
    ax[3].plot(fm, r["g_rhcp_rel"]); ax[3].set_ylabel("Realised RHCP gain\nrel. 1601.7 MHz (dB)")
    ax[3].set_ylim(-25, 2)
    ax[3].set_xlabel("Frequency (MHz)")
    for x in ax:
        x.axvspan(BAND[0] / 1e6, BAND[1] / 1e6, color="tab:green", alpha=0.15)
        x.axvline(1575.42, color="tab:red", ls="--", lw=0.8)
        x.grid(alpha=0.3)
    ax[0].set_title(f"Cavity model: a={a*1e3:.2f} mm, c={c*1e3:.2f} mm, feed d={d*1e3:.2f} mm")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "cavity_model_result.png"), dpi=130)

    # sensitivity: Dk spread and trim
    print("\nSensitivity of centre frequency:")
    for der in (-0.05, 0.05):
        ER_save = ER
        globals()["ER"] = ER_save + der
        mc2 = solve_modes(a, c)
        fm2 = analyse(a, c, d, [F_TARGET], modes_cache=mc2)["f_modes"]
        print(f"  Dk {ER_save+der:.2f}: fc = {np.sqrt(fm2[0]*fm2[1])/1e6:.1f} MHz")
        globals()["ER"] = ER_save
    for da in (-0.2e-3, 0.2e-3):
        mc2 = solve_modes(a + da, c)
        fm2 = analyse(a + da, c, d, [F_TARGET], modes_cache=mc2)["f_modes"]
        print(f"  side {1e3*(a+da):.2f} mm: fc = {np.sqrt(fm2[0]*fm2[1])/1e6:.1f} MHz")
