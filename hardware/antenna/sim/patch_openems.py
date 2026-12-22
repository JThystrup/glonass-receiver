#!/usr/bin/env python3
"""
openEMS full-wave model of the rev A dual-feed GLONASS L1 patch.

Geometry from dual_feed_design.json (written by dual_feed_model.py):
    square patch a = 47.85 mm on RO4350B 1.524 mm (Dk 3.66, Df 0.0037) over an 80 mm ground plane (--gnd 100 for a
    100 mm one), X probe at (-d, 0) and Y probe at (0, -d), d = 7.35 mm, grounded static-bleed
    via at the centre (patch top view: x right, y up, +z toward the sky)

Two FDTD runs, one per probe (the other probe loaded by its 50 ohm lumped port), give the 2-port S-matrix of the
patch at the probes and the far field of each run. The LNA-board side is added as circuits from dual_feed_model.py:
the probe rod through the LNA board, the 50 ohm lines and the C1517 hybrid (X on the coupled port, which leads; Y on
the direct port; 49.9 ohm on the isolated port). The two far fields are superposed with the probe currents that this
network drives, so the axial ratio, RHCP gain and LNA-side match include the real coupling between the feeds, the
hybrid's imbalance and the line losses. The run with the feeds swapped at the hybrid must come out LHCP.

Modelled: the patch board's routed 11 mm cut-out for the SMA legs at (-32, -32) mm, as a hole in the RO4350B. The
ground stays there, because the LNA board's ground continues right under the cut-out. The hole sits on the X/Y
symmetry diagonal, so it does not unbalance the two modes. Not modelled (second order): the three M3 screws (their
pads 10.7 mm from the patch corners, also symmetric about that diagonal), the LNA board and the SMA behind the
ground plane, and the coax.

Outputs in ./runs/<tag>/:
    summary.json (also low-elevation RHCP / LHCP gain, the back lobe and the power below the horizon, at F0),
    fields.npz (S, probe currents and far fields of both runs, for re-analysis), patch.s2p (bare patch at the probes),
    s_params.png (patch S11/S22/S21 and the match at the LNA), broadside.png (AR and RHCP/LHCP realised gain vs f),
    pattern.png (phi = 0 / 90 cuts at F0)

Usage
    python patch_openems.py                          # nominal design, typical C1517
    python patch_openems.py --sym                    # the same with one FDTD run (validated: 0.001 dB from two runs)
    python patch_openems.py --gnd 100 --sma-hole 0   # a 100 mm board (runs/gnd100_a47.88, with --a 47.88)
    python patch_openems.py --hybrid worst           # worst-case C1517 datasheet numbers
    python patch_openems.py --sweep a 48.6 49.1 6    # sweep a, d, dk or gnd (two FDTD runs per point)
    python patch_openems.py --sweep gnd 60 80 3 --sym   # one run per point: the Y run is the X run mirrored in x = y
    python patch_openems.py --reuse                  # re-analyse the runs still in the temp folder, no FDTD
    python patch_openems.py --radome 6               # flat 2 mm ASA lid 6 mm above the patch
    python patch_openems.py --selftest               # check the post-processing on cavity-model data (no openEMS)

Needs openEMS + CSXCAD Python bindings (https://docs.openems.de/install.html; the Windows build ships wheels, and
CSXCAD_INSTALL_PATH must point at the folder holding CSXCAD.dll). Two FDTD runs per point (one with --sym), about
15 min each on an 8-core laptop at the default 0.5 mm mesh (1.0 M cells, 56k timesteps to -50 dB). Converged: 0.5
and 0.35 mm patch meshes give the same resonance to 0.5 MHz, and so does a finer mesh round the patch
(--mesh-ratio 1.15 --mesh-max-div 30: 1601.0 MHz both, runs/res80_a47.85_fineouter vs runs/res80_a47.85_nohole).
"""
import argparse, json, os, shutil, sys, tempfile
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dual_feed_model as dfm  # noqa: E402

F0 = dfm.F_TARGET
BAND = dfm.BAND
GPS_L1 = 1575.42e6
ETA0 = 376.730313
P_AV = 0.01                                     # dfm.analyse drives the LNA port with 10 mW available
HYBRIDS = {"ideal": dict(),
           "typical": dict(amp_bal_db=0.45, phase_err_deg=-0.6),
           "worst": dict(il_db=0.3, amp_bal_db=1.0, phase_err_deg=4.0, iso_db=24, rl_db=21)}
F_S = np.linspace(1.50e9, 1.70e9, 401)          # S-parameters
F_FF = np.unique(np.concatenate([np.linspace(1.565e9, 1.640e9, 31), [BAND[0], BAND[1], F0, GPS_L1]]))
I0 = int(np.argmin(np.abs(F_FF - F0)))
TH_CUT = np.arange(-180.0, 181.0, 2.0)
TH_SPH, PH_SPH = np.arange(0.0, 181.0, 2.0), np.arange(0.0, 360.0, 6.0)
EL_PTS = (10, 20, 30, 45)                       # elevations (deg) for the low-sky figures in summary.json
SMA_CUTOUT_R = 5.5                              # mm, the patch board's routed SMA-leg cut-out (tools/gen_pcb.py)
TRAPZ = getattr(np, "trapezoid", None) or np.trapz


def s_to_z(S, z0=50.0):
    return np.array([z0 * (np.eye(2) + s) @ np.linalg.inv(np.eye(2) - s) for s in S])


def z_to_s(Z, z0=50.0):
    return np.array([(z - z0 * np.eye(2)) @ np.linalg.inv(z + z0 * np.eye(2)) for z in Z])


def patch_lines(a, points, res):
    """Mesh over the patch: the 1/3-2/3 rule at both metal edges, exact lines at the probes and the via, gaps <= res."""
    lo, hi = -a / 2, a / 2
    keys = sorted(set(np.round([lo - 2 * res / 3, lo + res / 3, hi - res / 3, hi + 2 * res / 3, *points], 6)))
    lines = [keys[0]]
    for x0, x1 in zip(keys[:-1], keys[1:]):
        n = max(1, int(np.ceil((x1 - x0) / res - 1e-9)))
        lines += list(np.linspace(x0, x1, n + 1)[1:])
    return lines


def run_fdtd(p, sim_path, active, far_field=True, run=True):
    """One FDTD run with probe `active` (0 = X, 1 = Y) excited; returns (ports, nf2ff). run=False only builds the
    model, to re-read a finished run that is still in sim_path."""
    from CSXCAD import ContinuousStructure
    from openEMS import openEMS
    from openEMS.physical_constants import C0, EPS0
    unit = 1e-3
    a, d, h, gnd = p.a, p.d, p.h, p.gnd
    f_start, f_stop = 1.45e9, 1.75e9
    lam_min = C0 / f_stop / unit                                    # mm

    FDTD = openEMS(NrTS=p.nrts, EndCriteria=p.end_criteria)
    FDTD.SetGaussExcite(0.5 * (f_start + f_stop), 0.5 * (f_stop - f_start))
    FDTD.SetBoundaryCond(["PML_8"] * 6)
    CSX = ContinuousStructure()
    FDTD.SetCSX(CSX)
    mesh = CSX.GetGrid()
    mesh.SetDeltaUnit(unit)

    sub = CSX.AddMaterial("RO4350B", epsilon=p.dk, kappa=2 * np.pi * F0 * EPS0 * p.dk * p.df)
    sub.AddBox([-gnd / 2, -gnd / 2, 0], [gnd / 2, gnd / 2, h], priority=0)
    cu = dict(conductivity=5.8e7, thickness=35e-6)
    CSX.AddConductingSheet("ground", **cu).AddBox([-gnd / 2, -gnd / 2, 0], [gnd / 2, gnd / 2, 0], priority=10)
    CSX.AddConductingSheet("patch", **cu).AddBox([-a / 2, -a / 2, h], [a / 2, a / 2, h], priority=10)
    CSX.AddMetal("centre_via").AddBox([0, 0, 0], [0, 0, h], priority=10)      # thin wire on the x = y = 0 lines
    hole = p.sma_hole > 0 and p.sma_hole + SMA_CUTOUT_R < gnd / 2
    if hole:      # no RO4350B in the SMA cut-out; the LNA board's ground continues under it, so the ground sheet stays
        c = p.sma_hole
        CSX.AddMaterial("sma_cutout", epsilon=p.sma_hole_er).AddCylinder([-c, -c, 0], [-c, -c, h], SMA_CUTOUT_R,
                                                                       priority=1)
    if p.radome > 0:
        rad = CSX.AddMaterial("radome", epsilon=p.radome_er, kappa=2 * np.pi * F0 * EPS0 * p.radome_er * 0.01)
        rad.AddBox([-gnd / 2, -gnd / 2, h + p.radome], [gnd / 2, gnd / 2, h + p.radome + p.radome_t], priority=1)
    # V = patch minus ground at the probe, I = current up the probe into the patch (openEMS lumped-port convention)
    ports = [FDTD.AddLumpedPort(1, 50, [-d, 0, 0], [-d, 0, h], "z", 1.0 if active == 0 else 0.0, priority=5),
             FDTD.AddLumpedPort(2, 50, [0, -d, 0], [0, -d, h], "z", 1.0 if active == 1 else 0.0, priority=5)]

    air = lam_min / 2 + 10
    xy = patch_lines(a, [-d, 0.0], p.mesh_fine) + [-gnd / 2, gnd / 2, -gnd / 2 - air, gnd / 2 + air]
    # No extra lines for the SMA cut-out: it is staircased on the graded mesh. CSXCAD's SmoothMeshLines only fills
    # gaps wider than the largest cell and does not grade between fixed lines that are already closer. Three lines
    # at the cut-out left a 2.24 mm cell right at the patch edge and pulled the resonance 3 MHz low; with
    # or without the hole itself the result was the same, so the hole's own effect is below the 0.5 MHz grid. The
    # radome's z lines can do the same: check the grid (--show) before trusting a radome run.
    top = h + air + max(p.radome + p.radome_t, 0)
    nz = max(3, int(np.ceil(h / p.mesh_fine - 1e-9)))              # cells across the substrate (3 at 0.5 mm)
    mz = [-air] + list(np.linspace(0, h, nz + 1)) + [h + k * h / nz for k in range(1, nz + 1)] + [top]
    if p.radome > 0:
        mz += [h + p.radome, h + p.radome + p.radome_t]
    mesh.AddLine("x", xy)
    mesh.AddLine("y", xy)
    mesh.AddLine("z", mz)
    for ax in "xyz":
        mesh.SmoothMeshLines(ax, lam_min / p.mesh_max_div, p.mesh_ratio)
    nf2ff = FDTD.CreateNF2FFBox() if far_field else None
    if not run:
        return ports, nf2ff

    if os.path.exists(sim_path):
        shutil.rmtree(sim_path)
    os.makedirs(sim_path)
    if p.show:
        CSX.Write2XML(os.path.join(sim_path, "patch.xml"))
        os.system('AppCSXCAD "%s"' % os.path.join(sim_path, "patch.xml"))
    FDTD.Run(sim_path, cleanup=True, verbose=1)
    return ports, nf2ff


def collect(p, base, run=True, sym=False):
    """Run both probes; return S (F_S), S and probe currents (F_FF), broadside / cut / sphere far fields per run, and
    the X probe's input impedance with Y loaded (F_S). sym: run the X probe only. The model, mesh included, is mirror-
    symmetric about x = y, which swaps the probes, so the Y run is the X run reflected. run=False re-reads the runs."""
    tags = ("_X",) if sym else ("_X", "_Y")
    runs = [run_fdtd(p, base + tag, k, run=run) for k, tag in enumerate(tags)]
    data = {}
    for key, fr in (("s", F_S), ("ff", F_FF)):
        S = np.zeros((len(fr), 2, 2), complex)
        I = np.zeros((len(fr), 2, 2), complex)                      # [f, probe, run]
        for k, (ports, _) in enumerate(runs):
            for prt in ports:
                prt.CalcPort(base + tags[k], fr)
            for j in range(2):
                S[:, j, k] = ports[j].uf_ref / ports[k].uf_inc
                I[:, j, k] = ports[j].if_tot
            if k == 0 and key == "s":
                data["Zin_s"] = ports[0].uf_tot / ports[0].if_tot
        if sym:
            S[:, :, 1], I[:, :, 1] = S[:, ::-1, 0], I[:, ::-1, 0]
        data["S_" + key], data["I_" + key] = S, I
    center = [0, 0, p.h * 1e-3]
    bs = np.zeros((len(F_FF), 2, 2), complex)                       # [f, (E_theta, E_phi), run]
    cut = np.zeros((len(TH_CUT), 2, 2, 2), complex)                 # [theta, phi 0/90, comp, run] at F0
    sph = np.zeros((len(TH_SPH), len(PH_SPH), 2, 2), complex)       # [theta, phi, comp, run] at F0
    for k, (_, nf2ff) in enumerate(runs):
        path = base + tags[k]
        r = nf2ff.CalcNF2FF(path, F_FF, [0.0], [0.0], center=center, outfile="nf2ff_broadside.h5",
                            read_cached=False)
        bs[:, 0, k] = [r.E_theta[i][0][0] for i in range(len(F_FF))]
        bs[:, 1, k] = [r.E_phi[i][0][0] for i in range(len(F_FF))]
        r = nf2ff.CalcNF2FF(path, [F0], TH_CUT, [0.0, 90.0], center=center, outfile="nf2ff_cuts.h5",
                            read_cached=False)
        cut[..., 0, k], cut[..., 1, k] = r.E_theta[0], r.E_phi[0]
        r = nf2ff.CalcNF2FF(path, [F0], TH_SPH, PH_SPH, center=center, outfile="nf2ff_sphere.h5",
                            read_cached=False)
        sph[..., 0, k], sph[..., 1, k] = r.E_theta[0], r.E_phi[0]
    if sym:
        # the reflection x <-> y takes direction (theta, phi) to (theta, 90 - phi), keeps E_theta and flips E_phi;
        # at the zenith (E_theta, E_phi) = (E_x, E_y), which it swaps
        bs[:, :, 1] = bs[:, ::-1, 0]
        cut[:, :, 0, 1], cut[:, :, 1, 1] = cut[:, ::-1, 0, 0], -cut[:, ::-1, 1, 0]
        jm = [int(np.argmin(np.abs((90.0 - ph) % 360.0 - PH_SPH))) for ph in PH_SPH]
        sph[:, :, 0, 1], sph[:, :, 1, 1] = sph[:, jm, 0, 0], -sph[:, jm, 1, 0]
    data.update(E_bs=bs, E_cut=cut, E_sph=sph)
    return data


def resonance(p, out):
    """X probe only (Y loaded by 50 ohm), no far field: where the patch resonates, for mesh-convergence checks."""
    import tempfile as _t
    path = os.path.join(_t.gettempdir(), "oems_res_%s" % os.path.basename(out))
    ports, _ = run_fdtd(p, path, 0, far_field=False)
    for prt in ports:
        prt.CalcPort(path, F_S)
    z = ports[0].uf_tot / ports[0].if_tot
    s11 = ports[0].uf_ref / ports[0].uf_inc
    i = int(np.argmax(z.real))
    res = dict(mesh_fine=p.mesh_fine, mesh_ratio=p.mesh_ratio, mesh_max_div=p.mesh_max_div, sma_hole=p.sma_hole,
               sma_hole_er=p.sma_hole_er, gnd=p.gnd, a=p.a, d=p.d, dk=p.dk, f_r11_peak_MHz=float(F_S[i] / 1e6), r11_peak=float(z.real[i]),
               x11_at_peak=float(z.imag[i]), f_s11_min_MHz=float(F_S[np.argmin(np.abs(s11))] / 1e6),
               s11_min_db=float(20 * np.log10(np.abs(s11).min())))
    os.makedirs(out, exist_ok=True)
    json.dump(res, open(os.path.join(out, "resonance.json"), "w"), indent=1)
    print(json.dumps(res, indent=1))
    return res


def rl(e):
    """RHCP / LHCP components (IEEE, exp(+jwt)) of (E_theta, E_phi) along the last axis."""
    return (e[..., 0] + 1j * e[..., 1]) / np.sqrt(2), (e[..., 0] - 1j * e[..., 1]) / np.sqrt(2)


def gain_db(e):
    return 10 * np.log10(np.maximum(4 * np.pi * np.abs(e) ** 2 / (2 * ETA0) / P_AV, 1e-30))   # r = 1 m


def sky_metrics(e, u):
    """GNSS pattern figures at F0 from the sphere field e [theta, phi, comp] (realised, at the LNA port) and the
    radiation intensity u [theta, phi]: RHCP and LHCP gain at low elevations (power mean and minimum over azimuth),
    the total gain straight down and anywhere 30 deg or more below the horizon, and the share of the radiated power
    that goes below the horizon."""
    e_r, e_l = rl(e)
    g_r, g_l = gain_db(e_r), gain_db(e_l)
    g_t = 10 * np.log10(10 ** (g_r / 10) + 10 ** (g_l / 10))
    pmean = lambda g: float(10 * np.log10(np.mean(10 ** (g / 10))))
    out = {}
    for el_deg in EL_PTS:
        k = int(np.argmin(np.abs(TH_SPH - (90 - el_deg))))
        out["rhcp_dBic_el%d_mean" % el_deg] = pmean(g_r[k])
        out["rhcp_dBic_el%d_min" % el_deg] = float(g_r[k].min())
        out["lhcp_dBic_el%d_mean" % el_deg] = pmean(g_l[k])
    out["total_dBi_nadir"] = pmean(g_t[-1])
    out["total_dBi_max_30_below"] = float(g_t[TH_SPH >= 120].max())
    th = np.radians(TH_SPH)
    w_th = u.sum(axis=1) * np.sin(th)
    up, dn = TH_SPH <= 90, TH_SPH >= 90
    p_up, p_dn = TRAPZ(w_th[up], th[up]), TRAPZ(w_th[dn], th[dn])
    out["below_horizon_power_pct"] = float(100 * p_dn / (p_up + p_dn))
    return out


def evaluate(p, data):
    """Add the LNA-board network and superpose the two runs."""
    a_m, d_m = p.a * 1e-3, p.d * 1e-3
    hyb = dfm.hybrid_s(**HYBRIDS[p.hybrid])
    z_s, z_ff = s_to_z(data["S_s"]), s_to_z(data["S_ff"])
    net_s = dfm.analyse(a_m, d_m, F_S, hyb=hyb, zp=z_s)
    net = dfm.analyse(a_m, d_m, F_FF, hyb=hyb, zp=z_ff)
    swp = dfm.analyse(a_m, d_m, F_FF, hyb=hyb, zp=z_ff, swap=True)
    w = np.array([np.linalg.solve(data["I_ff"][i], net["ip"][i]) for i in range(len(F_FF))])      # run weights
    w_swp = np.array([np.linalg.solve(data["I_ff"][i], swp["ip"][i]) for i in range(len(F_FF))])
    e = np.einsum("fcr,fr->fc", data["E_bs"], w)
    er, el = rl(e)
    ar = 20 * np.log10((np.abs(er) + np.abs(el)) / np.maximum(np.abs(np.abs(er) - np.abs(el)), 1e-30))
    er_s, el_s = rl(np.einsum("fcr,fr->fc", data["E_bs"], w_swp))
    res = dict(net_s=net_s, net=net, ar=ar, g_r=gain_db(er), g_l=gain_db(el),
               xpd_swapped_at_f0=float(20 * np.log10(np.abs(er_s[I0]) / np.abs(el_s[I0]))), z_ff=z_ff)
    if "E_cut" in data:
        er_c, el_c = rl(data["E_cut"] @ w[I0])
        res.update(g_r_cut=gain_db(er_c), g_l_cut=gain_db(el_c))
        u = np.sum(np.abs(data["E_sph"] @ w[I0]) ** 2, axis=-1) / (2 * ETA0)                   # W/sr at 1 m
        th = np.radians(TH_SPH)
        p_rad = TRAPZ(u.sum(axis=1) * np.radians(PH_SPH[1] - PH_SPH[0]) * np.sin(th), th)
        ip = net["ip"][I0]
        p_patch = 0.5 * np.real(np.conj(ip) @ (z_ff[I0] @ ip))
        res.update(rad_eff=float(p_rad / p_patch), tot_eff=float(p_rad / P_AV),
                   directivity_dbi=float(10 * np.log10(4 * np.pi * u.max() / p_rad)),
                   sky=sky_metrics(data["E_sph"] @ w[I0], u))
    return res


def report(p, data, res, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(out, exist_ok=True)
    S = data["S_s"]
    sdb = 20 * np.log10(np.abs(S))
    inb = (F_FF >= BAND[0] - 1) & (F_FF <= BAND[1] + 1)
    inb_s = (F_S >= BAND[0]) & (F_S <= BAND[1])
    j_s0 = int(np.argmin(np.abs(F_S - F0)))
    jg = int(np.argmin(np.abs(F_FF - GPS_L1)))
    zx = res["z_ff"][I0]
    summ = dict(
        params=dict(vars(p)),
        patch_s11_min_MHz=float(F_S[np.argmin(sdb[:, 0, 0])] / 1e6),
        patch_s22_min_MHz=float(F_S[np.argmin(sdb[:, 1, 1])] / 1e6),
        patch_s21_db_at_f0=float(sdb[j_s0, 1, 0]),
        patch_z11_at_f0=[float(zx[0, 0].real), float(zx[0, 0].imag)],
        patch_z22_at_f0=[float(zx[1, 1].real), float(zx[1, 1].imag)],
        lna_s11_db_at_f0=float(res["net_s"]["s11_in"][j_s0]),
        lna_s11_db_worst_in_band=float(res["net_s"]["s11_in"][inb_s].max()),
        ar_db_at_f0=float(res["ar"][I0]),
        ar_db_max_in_band=float(res["ar"][inb].max()),
        f_ar_min_MHz=float(F_FF[np.argmin(res["ar"])] / 1e6),
        realised_rhcp_gain_dBic_at_f0=float(res["g_r"][I0]),
        realised_rhcp_gain_dBic_min_in_band=float(res["g_r"][inb].min()),
        rhcp_over_lhcp_db_min_in_band=float((res["g_r"] - res["g_l"])[inb].min()),
        realised_rhcp_gain_dBic_at_gps_l1=float(res["g_r"][jg]),
        gps_l1_rejection_dB=float(res["g_r"][I0] - res["g_r"][jg]),
        sense="RHCP" if res["g_r"][I0] > res["g_l"][I0] else "LHCP",
        swapped_feeds_rhcp_over_lhcp_db=res["xpd_swapped_at_f0"],
    )
    if "Zin_s" in data:
        summ["patch_r_peak_MHz"] = float(F_S[np.argmax(data["Zin_s"].real)] / 1e6)    # X probe, Y loaded
    for k in ("rad_eff", "tot_eff", "directivity_dbi"):
        if k in res:
            summ[k] = res[k]
    summ.update(res.get("sky", {}))
    json.dump(summ, open(os.path.join(out, "summary.json"), "w"), indent=2)
    np.savez_compressed(os.path.join(out, "fields.npz"), F_S=F_S, F_FF=F_FF, TH_CUT=TH_CUT, TH_SPH=TH_SPH,
                        PH_SPH=PH_SPH, **data)

    with open(os.path.join(out, "patch.s2p"), "w") as fh:
        fh.write("! rev A dual-feed GLONASS patch at the probes, openEMS (1 = X probe, 2 = Y probe)\n# Hz S RI R 50\n")
        for fi, s in zip(F_S, S):
            fh.write("%.0f %s\n" % (fi, " ".join("%.6f %.6f" % (x.real, x.imag) for x in (s[0, 0], s[1, 0], s[0, 1], s[1, 1]))))

    fig, ax = plt.subplots(figsize=(7, 4.5))
    for (i, j), lab in (((0, 0), "S11 patch, X"), ((1, 1), "S22 patch, Y"), ((1, 0), "S21 X-Y coupling")):
        ax.plot(F_S / 1e6, sdb[:, i, j], label=lab)
    ax.plot(F_S / 1e6, res["net_s"]["s11_in"], "k", lw=2, label="S11 at the LNA (with hybrid)")
    ax.set_ylim(-45, 0); ax.set_xlabel("MHz"); ax.set_ylabel("dB"); ax.legend(fontsize=8)
    ax.axvspan(BAND[0] / 1e6, BAND[1] / 1e6, color="tab:green", alpha=0.15)
    ax.axvline(GPS_L1 / 1e6, color="tab:red", ls="--", lw=0.8); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, "s_params.png"), dpi=130); plt.close(fig)

    fig, ax = plt.subplots(2, 1, figsize=(7, 7), sharex=True)
    ax[0].plot(F_FF / 1e6, res["ar"]); ax[0].set_ylabel("Broadside AR (dB)"); ax[0].set_ylim(0, 10)
    ax[1].plot(F_FF / 1e6, res["g_r"], label="RHCP"); ax[1].plot(F_FF / 1e6, res["g_l"], label="LHCP")
    ax[1].set_ylabel("Realised gain at the LNA port, broadside (dBic)"); ax[1].legend(); ax[1].set_xlabel("MHz")
    for x in ax:
        x.axvspan(BAND[0] / 1e6, BAND[1] / 1e6, color="tab:green", alpha=0.15)
        x.axvline(GPS_L1 / 1e6, color="tab:red", ls="--", lw=0.8); x.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, "broadside.png"), dpi=130); plt.close(fig)

    if "g_r_cut" in res:
        fig, ax = plt.subplots(1, 2, figsize=(11, 4.5), sharey=True)
        for k, name in enumerate(("phi = 0", "phi = 90")):
            ax[k].plot(TH_CUT, res["g_r_cut"][:, k], label="RHCP")
            ax[k].plot(TH_CUT, res["g_l_cut"][:, k], label="LHCP")
            ax[k].set_title("%s, %.1f MHz" % (name, F0 / 1e6)); ax[k].set_xlabel("theta (deg)")
            ax[k].set_ylim(-30, 10); ax[k].grid(alpha=0.3)
        ax[0].set_ylabel("Realised gain (dBic)"); ax[0].legend()
        fig.tight_layout(); fig.savefig(os.path.join(out, "pattern.png"), dpi=130); plt.close(fig)
    print(json.dumps(summ, indent=2))
    return summ


def selftest():
    """Feed evaluate() with cavity-model 'runs' and check that it reproduces dual_feed_model.analyse()."""
    j = json.load(open(os.path.join(HERE, "dual_feed_design.json")))
    p = argparse.Namespace(a=j["a"] * 1e3, d=j["d"] * 1e3, hybrid="typical")
    a, d = j["a"], j["d"]
    s = np.sin(np.pi * d / (a + 2 * dfm.delta_l(a)))
    zp = np.array([dfm.patch_z(a, d, f)[0] for f in F_FF])
    # each run: 1 V behind 50 ohm on one probe, 50 ohm on the other; broadside field (E_theta, E_phi) = s (I_X, I_Y)
    i_runs = np.array([np.linalg.solve(z + 50 * np.eye(2), np.eye(2)) for z in zp])
    data = dict(S_s=z_to_s(np.array([dfm.patch_z(a, d, f)[0] for f in F_S])), S_ff=z_to_s(zp), I_ff=i_runs,
                E_bs=s * i_runs)
    # idealised patterns for the cut / sphere code path: x-polarised (cos phi, -sin phi cos th), y (sin phi, cos phi cos th)
    def pattern(th, ph):
        th, ph = np.radians(th)[:, None], np.radians(ph)[None, :]
        px = np.stack(np.broadcast_arrays(np.cos(ph), -np.sin(ph) * np.cos(th)), axis=-1)
        py = np.stack(np.broadcast_arrays(np.sin(ph), np.cos(ph) * np.cos(th)), axis=-1)
        return s * (px[..., None] * i_runs[I0][0] + py[..., None] * i_runs[I0][1])     # [th, ph, comp, run]
    data.update(E_cut=pattern(TH_CUT, [0.0, 90.0]), E_sph=pattern(TH_SPH, PH_SPH))
    res = evaluate(p, data)
    k0 = int(np.argmin(np.abs(TH_CUT)))
    d_cut = abs(res["g_r_cut"][k0, 0] - res["g_r"][I0])
    print("selftest: cut at theta 0 vs broadside RHCP gain %.2e dB, directivity of the idealised pattern %.2f dBi"
          % (d_cut, res["directivity_dbi"]))
    ref = dfm.analyse(a, d, F_FF, hyb=dfm.hybrid_s(**HYBRIDS["typical"]))
    d_ar = np.abs(res["ar"] - ref["ar_db"]).max()
    print("selftest: max |AR - cavity model AR| = %.2e dB, AR at F0 %.2f dB, swapped feeds RHCP/LHCP %.1f dB"
          % (d_ar, res["ar"][I0], res["xpd_swapped_at_f0"]))
    ok = d_ar < 1e-6 and d_cut < 1e-9 and res["xpd_swapped_at_f0"] < -20 and res["ar"][I0] < 1.0
    print("SELFTEST", "PASSED" if ok else "FAILED")
    return 0 if ok else 1


def main():
    j = json.load(open(os.path.join(HERE, "dual_feed_design.json")))
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", type=float, default=round(j["a"] * 1e3, 3), help="patch side (mm)")
    ap.add_argument("--d", type=float, default=round(j["d"] * 1e3, 3), help="probe offset from the centre (mm)")
    ap.add_argument("--h", type=float, default=1.524, help="substrate thickness (mm)")
    ap.add_argument("--dk", type=float, default=3.66)
    ap.add_argument("--df", type=float, default=0.0037)
    ap.add_argument("--gnd", type=float, default=80.0, help="square ground plane side (mm), = the board size")
    ap.add_argument("--sma-hole", dest="sma_hole", type=float, default=32.0,
                    help="SMA cut-out centre at (-v, -v) mm (gen_pcb.py: SMA_X - CX); 0 = no cut-out")
    ap.add_argument("--sma-hole-er", dest="sma_hole_er", type=float, default=1.0,
                    help="permittivity in the cut-out (1 = air; the substrate's value keeps only its mesh lines)")
    ap.add_argument("--hybrid", choices=sorted(HYBRIDS), default="typical")
    ap.add_argument("--radome", type=float, default=0.0, help="lid gap above patch (mm), 0 = none")
    ap.add_argument("--radome-t", dest="radome_t", type=float, default=2.0)
    ap.add_argument("--radome-er", dest="radome_er", type=float, default=3.0, help="ASA ~2.9-3.1")
    ap.add_argument("--mesh-fine", dest="mesh_fine", type=float, default=0.5)
    ap.add_argument("--mesh-ratio", dest="mesh_ratio", type=float, default=1.3, help="max growth between cells")
    ap.add_argument("--mesh-max-div", dest="mesh_max_div", type=float, default=20, help="largest cell = lambda / this")
    ap.add_argument("--nrts", type=int, default=200000, help="timestep limit (the end criterion normally stops first)")
    ap.add_argument("--end-criteria", dest="end_criteria", type=float, default=1e-5, help="stop at this energy decay")
    ap.add_argument("--tag", default=None, help="name of the runs/<tag> output folder")
    ap.add_argument("--show", action="store_true", help="open AppCSXCAD before running")
    ap.add_argument("--sweep", nargs=4, metavar=("PARAM", "START", "STOP", "N"))
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--resonance-only", dest="resonance_only", action="store_true",
                    help="X probe only, no far field: resonance for mesh-convergence checks")
    ap.add_argument("--sym", action="store_true", help="one FDTD run (X probe); the Y run follows by the x = y mirror")
    ap.add_argument("--reuse", action="store_true",
                    help="re-read the finished runs left in the temp folder for this tag instead of running FDTD")
    p = ap.parse_args()
    if p.selftest:
        return selftest()

    tmp = tempfile.gettempdir()
    if p.resonance_only:
        resonance(p, os.path.join(HERE, "runs", p.tag or "resonance_mesh%g" % p.mesh_fine))
        return 0
    if p.sweep:
        name, lo, hi, n = p.sweep[0], float(p.sweep[1]), float(p.sweep[2]), int(p.sweep[3])
        rows = []
        for v in np.linspace(lo, hi, n):
            setattr(p, name, float(v))
            tag = "sweep_%s_%.3f" % (name, v)
            data = collect(p, os.path.join(tmp, "oems_" + tag), run=not p.reuse, sym=p.sym)
            rows.append(report(p, data, evaluate(p, data), os.path.join(HERE, "runs", tag)))
        print("\n%6s | f_R MHz | S11 LNA | AR max | G_R zenith | G_R el10 | G_R el20 | LHCP el10 | nadir | below hor | eff"
              % name)
        for row in rows:
            print("%6.3f | %7.1f | %7.1f | %6.2f | %10.2f | %8.2f | %8.2f | %9.2f | %5.1f | %8.1f %% | %3.0f %%" % (
                row["params"][name], row["patch_r_peak_MHz"], row["lna_s11_db_worst_in_band"], row["ar_db_max_in_band"],
                row["realised_rhcp_gain_dBic_min_in_band"], row["rhcp_dBic_el10_mean"], row["rhcp_dBic_el20_mean"],
                row["lhcp_dBic_el10_mean"], row["total_dBi_nadir"], row["below_horizon_power_pct"],
                100 * row["tot_eff"]))
    else:
        tag = p.tag or ("nominal" if p.hybrid == "typical" and p.radome == 0 else "%s_radome%g" % (p.hybrid, p.radome))
        data = collect(p, os.path.join(tmp, "oems_" + tag), run=not p.reuse, sym=p.sym)
        report(p, data, evaluate(p, data), os.path.join(HERE, "runs", tag))
    return 0


if __name__ == "__main__":
    sys.exit(main())
