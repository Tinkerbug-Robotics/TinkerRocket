"""tools/accel_cal_six_face.py's solve (#1629): a sphere fit -- the offset and a per-axis scale such that all six
faces' corrected readings are one g long -- so faces a few degrees off square, tilted unequally between the up and
down face of an axis, do not bias the offset. The apps' solvers (AccelSixFace.swift / AccelSixFace.kt) are the same
fit and pin the same cases."""

from __future__ import annotations

import importlib.util
import math
import random
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
_spec = importlib.util.spec_from_file_location("accel_cal_six_face", REPO_ROOT / "tools" / "accel_cal_six_face.py")
acs = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(acs)

G = 9.80665
# the user's first run on the Beetle (2026-10-17): each face's tilt off its axis, deg
USER_TILTS = {(0, 1): 9.1, (0, -1): 5.0, (1, 1): 6.9, (1, -1): 4.5, (2, 1): 3.7, (2, -1): 9.0}


def faces(offset, scale, tilts, rng):
    out = {}
    for (ax, sg), t in tilts.items():
        f = [0.0, 0.0, 0.0]
        f[ax] = sg * G * math.cos(math.radians(t))
        other = (ax + rng.choice((1, 2))) % 3
        f[other] += rng.choice((1, -1)) * G * math.sin(math.radians(t))
        out[(ax, sg)] = {"mean": [scale[i] * f[i] + offset[i] for i in range(3)]}
    return out


def per_axis(fc):
    return [0.5 * (fc[(a, 1)]["mean"][a] + fc[(a, -1)]["mean"][a]) for a in range(3)]


def test_the_fit_recovers_the_offset_whatever_the_faces_tilt():
    rng = random.Random(11)
    worst_fit = worst_avg = 0.0
    for _ in range(200):
        b = [rng.gauss(0, 15e-3 * G) for _ in range(3)]
        s = [1 + rng.gauss(0, 0.004) for _ in range(3)]
        fc = faces(b, s, USER_TILTS, rng)
        off, scl, converged = acs.solve(fc, G)
        assert converged
        worst_fit = max(worst_fit, max(abs(off[i] - b[i]) for i in range(3)))
        worst_avg = max(worst_avg, max(abs(per_axis(fc)[i] - b[i]) for i in range(3)))
        assert all(abs(scl[i] - s[i]) < 1e-6 for i in range(3))
    assert worst_fit < 1.5e-3 * G            # under 1.5 mg (noise-free: essentially exact)
    assert worst_avg > 1.5e-3 * G            # the per-axis average alone is not: the reason for the fit


def test_square_faces_and_a_scale_out_of_range():
    rng = random.Random(3)
    b, s = [0.30, -0.45, 0.12], [1.0, 1.0, 1.0]
    off, scl, converged = acs.solve(faces(b, s, {k: 0.0 for k in USER_TILTS}, rng), G)
    assert converged and all(abs(off[i] - b[i]) < 1e-6 for i in range(3))
    off, scl, converged = acs.solve(faces(b, [1.06, 1.0, 1.0], USER_TILTS, rng), G)
    assert converged and not 0.97 <= scl[0] <= 1.03   # the script refuses to write it (outside 0.97-1.03)


# ---------- the high-g, aligned to the low-g (RocketComputerTypes.h, HG_CAL_*) ----------
# A board's two accelerometers as real ones differ: reading = S a + offset (board frame), the high-g with a full
# 3x3 S (scale and cross-axis), the low-g with a scale per axis. The six faces' fit must find l = M h - b with
# M = S_lg S_hg^-1 and b = M c_hg - o_lg, whatever the faces' tilts. The apps' fits (AccelSixFace.swift / .kt) pin
# the same cases.

S_LG = [1.0006, 0.9991, 1.0004]
O_LG = [-0.0155, -0.1324, -0.0306]
S_HG = [[0.9921, -0.0047, 0.0030], [0.0029, 1.0068, -0.0054], [-0.0016, 0.0051, 0.9880]]
C_HG = [0.98, -1.47, 0.62]           # the high-g's own zero-g, m/s^2 (100-150 mg, as on the V9)
SD_LG, SD_HG, N = 0.019, 0.56, 11340   # one 3 s window at 3780 Hz on the V9 (2026-10-17 bench log): 1.9 and 57 mg


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def inv3(a):
    m = acs.inverse(a)
    return m


def as_matrix(s):
    """A channel's S: a scale per axis (a list), or a full 3x3 (scale, cross-axis)."""
    return s if isinstance(s[0], list) else [[s[i] if i == j else 0.0 for j in range(3)] for i in range(3)]


def truth_alignment(s_lg=S_LG, s_hg=S_HG, o_lg=O_LG, c_hg=C_HG):
    M = matmul(as_matrix(s_lg), inv3(s_hg))
    b = [sum(M[i][j] * c_hg[j] for j in range(3)) - o_lg[i] for i in range(3)]
    return [x for row in M for x in row], b


def board_faces(tilts, rng, s_lg=S_LG, s_hg=S_HG, o_lg=O_LG, c_hg=C_HG, noise=0.0, quad=(0.0, 0.0, 0.0)):
    """Six faces' windows: the true specific force a (one g, tilted), each channel's mean of it, with Gaussian
    noise of SD / sqrt(N) when `noise` (a multiplier), and the high-g's even-order nonlinearity quad_i * a_i^2."""
    out = {}
    for (ax, sg), t in tilts.items():
        a = [0.0, 0.0, 0.0]
        a[ax] = sg * G * math.cos(math.radians(t))
        other = (ax + rng.choice((1, 2))) % 3
        a[other] += rng.choice((1, -1)) * G * math.sin(math.radians(t))
        l = [sum(as_matrix(s_lg)[i][j] * a[j] for j in range(3)) + o_lg[i] for i in range(3)]
        h = [sum(s_hg[i][j] * a[j] for j in range(3)) + c_hg[i] + quad[i] * a[i] ** 2 for i in range(3)]
        if noise:
            l = [x + rng.gauss(0, noise * SD_LG / math.sqrt(N)) for x in l]
            h = [x + rng.gauss(0, noise * SD_HG / math.sqrt(N)) for x in h]
        out[(ax, sg)] = {"mean": l, "sd": [SD_LG] * 3, "n": N, "hg": {"mean": h, "sd": [SD_HG] * 3}}
    return out


def both_fits(fc):
    off, scl, conv = acs.solve(fc, G)
    assert conv
    return off, scl, acs.solve_high_g(fc, off, scl, G)


def test_the_alignment_recovers_scale_cross_axis_and_offset_whatever_the_tilts():
    rng = random.Random(5)
    M_true, b_true = truth_alignment()
    for tilts in (USER_TILTS, {k: 0.0 for k in USER_TILTS}):
        _, _, hg = both_fits(board_faces(tilts, rng))
        assert hg["problems"] == [] and hg["disagree"] == []
        assert max(abs(hg["matrix"][k] - M_true[k]) for k in range(9)) < 1e-9
        assert max(abs(hg["bias"][i] - b_true[i]) for i in range(3)) < 1e-9
        assert hg["max"] < 1e-9
        # and its own gravity fit finds the high-g's zero-g where the alignment says it is (to 0.1 mg: the
        # sphere fit has no cross-axis terms)
        assert max(abs(hg["own"]["offset"][i] - C_HG[i]) for i in range(3)) < 0.2e-3 * G
        assert max(abs(hg["implied_zero"][i] - C_HG[i]) for i in range(3)) < 1e-9


def test_with_bench_noise_the_errors_match_the_reported_sigma():
    rng = random.Random(1629)
    M_true, b_true = truth_alignment()
    z_m, z_b, false_alarms, trials = [], [], 0, 400
    for _ in range(trials):
        _, _, hg = both_fits(board_faces(USER_TILTS, rng, noise=1.0))
        assert hg["problems"] == []
        z_m += [(hg["matrix"][k] - M_true[k]) / hg["sigma_matrix"][k] for k in range(9)]
        z_b += [(hg["bias"][i] - b_true[i]) / hg["sigma_bias"][i] for i in range(3)]
        false_alarms += bool(hg["disagree"])
    rms = lambda z: math.sqrt(sum(x * x for x in z) / len(z))
    # the reported sigma carries the noise floor (drift, slow noise) on top of SD / sqrt(n): honest or cautious
    assert 0.3 < rms(z_m) < 1.1 and 0.3 < rms(z_b) < 1.1
    assert false_alarms / trials < 0.02
    # what a 3 s face buys: the scale to a few hundredths of a percent, the offset to a few tenths of a mg
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, noise=1.0))
    assert max(hg["sigma_matrix"][k] for k in (0, 4, 8)) < 5e-4
    assert max(hg["sigma_bias"]) < 0.5e-3 * G


def test_a_disagreeing_high_g_is_flagged_and_the_low_g_alignment_still_saved():
    # an even-order nonlinearity of 4 mg at one g on the high-g's Z (its datasheet allows 2 % of full scale):
    # its own gravity fit takes it all as offset, the alignment a third of it, and the faces' residual stays
    # under the limit
    rng = random.Random(7)
    q = 4e-3 * G / G ** 2
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, quad=(0.0, 0.0, q)))
    assert hg["disagree"] == [2]
    assert abs(hg["d_offset"][2]) > 2e-3 * G
    assert hg["problems"] == []                      # the alignment to the low-g is what is saved
    # a worse one leaves a face further from the low-g than the limit: not saved
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, quad=(0.0, 0.0, 1.5 * q)))
    assert "residual" in hg["problems"]


# A same-IC board as a real one is: each channel's axes a little off orthogonal (the symmetric cross-axis terms,
# ~1 % on a MEMS part), the high-g turned 0.3 deg against the low-g, and the faces hand-placed 4-9 deg off square.
# The two channels' own gravity fits have no cross-axis terms, so non-orthogonality on tilted faces moves each by
# mg and tenths of a percent: the agreement test compared the high-g's fit with the low-g's fit through M until
# 2026-12, and on this board it reported a difference on every run. Now it fits the same faces both ways.
S_LG_SAME_IC = [[1.0006, 0.0090, -0.0070], [0.0090, 0.9991, 0.0080], [-0.0070, 0.0080, 1.0004]]
S_HG_SAME_IC = matmul([[1.0, -0.0052, 0.0], [0.0052, 1.0, 0.0], [0.0, 0.0, 1.0]],   # 0.3 deg about Z
                      [[0.9921, -0.0100, 0.0090], [-0.0100, 1.0068, -0.0110], [0.0090, -0.0110, 0.9880]])


def test_a_still_same_ic_board_passes():
    rng = random.Random(1629)
    M_true, b_true = truth_alignment(s_lg=S_LG_SAME_IC, s_hg=S_HG_SAME_IC)
    fc = board_faces(USER_TILTS, rng, s_lg=S_LG_SAME_IC, s_hg=S_HG_SAME_IC)
    off, scl, hg = both_fits(fc)
    assert hg["problems"] == [] and hg["disagree"] == []
    assert max(abs(hg["matrix"][k] - M_true[k]) for k in range(9)) < 1e-9
    # the comparison that failed: M's diagonal against the two own fits' scale ratio, past its 3 sigma (0.18 %)
    old_d_scl = [hg["matrix"][4 * i] - scl[i] / hg["own"]["scale"][i] for i in range(3)]
    assert max(abs(x) for x in old_d_scl) > 0.002
    # like for like, the two fits are the same fit: on a board this affine they agree exactly
    assert max(abs(hg["d_offset"][i]) for i in range(3)) < 1e-9
    assert max(abs(hg["d_scale"][i]) for i in range(3)) < 1e-12
    # with the bench's noise on every face: saved, and the agreement line quiet
    false_alarms, trials = 0, 400
    for _ in range(trials):
        _, _, hg = both_fits(board_faces(USER_TILTS, rng, s_lg=S_LG_SAME_IC, s_hg=S_HG_SAME_IC, noise=1.0))
        assert hg["problems"] == []
        false_alarms += bool(hg["disagree"])
    assert false_alarms / trials < 0.02


def test_a_real_misalignment_or_a_bad_high_g_still_fails():
    rng = random.Random(23)
    c, s = math.cos(math.radians(2.5)), math.sin(math.radians(2.5))
    turned = matmul([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], S_HG_SAME_IC)    # 2.5 deg off the low-g
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, s_lg=S_LG_SAME_IC, s_hg=turned, noise=1.0))
    assert hg["problems"] == ["cross"]
    flipped = [row[:] for row in S_HG_SAME_IC]
    flipped[1] = [-x for x in flipped[1]]                                           # Y read with the wrong sign
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, s_lg=S_LG_SAME_IC, s_hg=flipped, noise=1.0))
    assert "scale" in hg["problems"]
    # a high-g whose zero-g walks 4 mg a face (warming up) no longer fits the low-g: not saved
    fc = board_faces(USER_TILTS, rng, s_lg=S_LG_SAME_IC, s_hg=S_HG_SAME_IC, noise=1.0)
    for k, key in enumerate(sorted(fc)):
        fc[key]["hg"]["mean"] = [x + 4e-3 * G * k for x in fc[key]["hg"]["mean"]]
    _, _, hg = both_fits(fc)
    assert "residual" in hg["problems"]
    # and a nonlinear one on a non-orthogonal board is still told apart from it
    q = 4e-3 * G / G ** 2
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, s_lg=S_LG_SAME_IC, s_hg=S_HG_SAME_IC, quad=(0.0, 0.0, q)))
    assert hg["disagree"] == [2] and hg["problems"] == []


def test_the_high_g_refusals():
    rng = random.Random(9)
    s = [[1.045, 0, 0], [0, 1, 0], [0, 0, 1]]        # a ratio 4.5 % off: no ISM6 is trimmed that badly
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, s_hg=s))
    assert hg["problems"] == ["scale"]
    s = [[1, 0.05, 0], [0, 1, 0], [0, 0, 1]]
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, s_hg=s))
    assert hg["problems"] == ["cross"]
    _, _, hg = both_fits(board_faces(USER_TILTS, rng, c_hg=[12.0, 0.0, 0.0]))
    assert hg["problems"] == ["bias"]
    fc = board_faces(USER_TILTS, rng)
    fc[(1, -1)]["hg"] = None                         # an older flight or out computer: no high-g in its frames
    off, scl, conv = acs.solve(fc, G)
    assert acs.solve_high_g(fc, off, scl, G)["problems"] == ["no_high_g"]


def test_the_status_frame_with_and_without_the_high_g():
    fixtures = REPO_ROOT / "tests_cpp" / "fixtures" / "wire" / "fileops"
    old = acs.parse((fixtures / "accelcal_0xD1_40.bin").read_bytes())
    assert old is not None and old["hg"] is None
    new = acs.parse((fixtures / "accelcal_0xD1_114.bin").read_bytes())
    assert new["n"] == old["n"] and new["offset"] == old["offset"]
    h = new["hg"]
    assert h["flags"] == acs.HGF_STORED | acs.HGF_APPLIED | acs.HGF_BIAS and h["bias_src"] == 2
    assert abs(h["matrix"][0] - 1.0081) < 1e-6 and abs(h["bias"][1] - 1.48) < 1e-6
    import struct
    payload = struct.pack(acs.FMT_HG_APPLY, acs.HG_OP_STORE, *([1.0] * 9), 0.1, 0.2, 0.3)
    assert len(payload) == 49


def test_check_puts_the_stored_correction_on_a_new_attitude():
    # --check: the stored M and b make an attitude the fit never saw read as the low-g (a 45 deg tilt here)
    M, b = truth_alignment()
    a = [G * math.cos(math.radians(45)), 0.0, G * math.sin(math.radians(45))]
    l = [S_LG[i] * a[i] + O_LG[i] for i in range(3)]
    h = [sum(S_HG[i][j] * a[j] for j in range(3)) + C_HG[i] for i in range(3)]
    d = acs.check_face({"mean": l, "hg": {"mean": h}}, {"hg": {"matrix": M, "bias": b}})
    assert max(abs(x) for x in d) < 1e-9
    assert acs.check_face({"mean": l, "hg": None}, {"hg": {"matrix": M, "bias": b}}) is None


# -- The three 45-degree poses (2026-12-18): the axes' cross-talk, which six faces cannot see -------------------------

S_CROSS = [[1.0006, 0.0090, -0.0070], [0.0090, 0.9991, 0.0080], [-0.0070, 0.0080, 1.0004]]


def posed(pose, in_plane=45.0, level=0.0):
    t, l = math.radians(in_plane), math.radians(level)
    u = [0.0, 0.0, 0.0]
    u[pose[0]] = math.cos(t) * math.cos(l)
    u[pose[1]] = math.sin(t) * math.cos(l)
    u[3 - pose[0] - pose[1]] = math.sin(l)
    return u


def cross_board(u, offset, s):
    return [offset[i] + G * sum(s[i][j] * u[j] for j in range(3)) for i in range(3)]


def test_a_pose_is_on_target_with_both_axes_twenty_five_up_and_the_third_ten_of_level():
    for pose in acs.POSES:
        p, up, off, on = acs.which_pose([G * x for x in posed(pose)])
        assert p == pose and on and off < 1e-6
        assert abs(up[pose[0]] - 45) < 1e-9 and abs(up[pose[1]] - 45) < 1e-9
    assert acs.which_pose([G * x for x in posed((0, 2), 27, 9.5)])[3]
    assert not acs.which_pose([G * x for x in posed((0, 2), 45, 10.5)])[3]
    assert not acs.which_pose([G * x for x in posed((0, 2), 66, 0)])[3]
    # as the apps tell them: a face, a face askew, a pose, a pose short of its target
    assert acs.classify([G * x for x in posed((0, 1), 81)])[:2] == ("face", (1, 1))
    assert acs.classify([G * x for x in posed((0, 1), 75)])[:2] == ("askew", (1, 1))
    assert acs.classify([G * x for x in posed((1, 2))])[:2] == ("pose", (1, 2))
    assert acs.classify([G * x for x in posed((0, 1), 45, 15)])[:2] == ("near", (0, 1))
    assert acs.classify([G / math.sqrt(3)] * 3)[0] == "near"
    # any of a pair's four diagonals is that pose
    assert acs.classify([G * math.sqrt(0.5), -G * math.sqrt(0.5), 0.0])[:2] == ("pose", (0, 1))


def test_any_diagonal_is_the_pose_and_the_users_plus_y_minus_z_is_kept():
    for pose in acs.POSES:
        for sa, sb in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            u = posed(pose, 40, 4)
            u[pose[0]] *= sa
            u[pose[1]] *= sb
            p, up, off, on = acs.which_pose([G * x for x in u])
            assert p == pose and on
            assert abs(off - math.degrees(math.acos(math.cos(math.radians(5)) * math.cos(math.radians(4))))) < 1e-6
    # the user's first try (2026-12-18): the + diagonals alone called it +Y UP, 41 deg off vertical
    mean = [-0.472, 7.406, -6.404]
    kind, which, up = acs.classify(mean)
    assert (kind, which) == ("pose", (1, 2))
    assert acs.pose_angles(which, up) == "+Y 49 deg up, -Z 41 deg up, X 3 deg off level"
    assert acs.pose_name(which) == "Y-Z 45deg"


def test_the_cross_talk_biases_the_six_faces_and_the_three_poses_take_it_out():
    o = [30e-3 * G, -46e-3 * G, 12e-3 * G]
    fc = {}
    for (ax, sg), t in USER_TILTS.items():
        u = [0.0, 0.0, 0.0]
        u[ax] = sg * math.cos(math.radians(t))
        u[(ax + 1) % 3] = math.sin(math.radians(t))   # an axis's two faces lean alike
        fc[(ax, sg)] = {"mean": cross_board(u, o, S_CROSS)}
    poses = {p: {"mean": cross_board(posed(p), o, S_CROSS)} for p in acs.POSES}
    b6, _, ok6 = acs.solve(fc, G)
    assert ok6 and max(abs(b6[i] - o[i]) for i in range(3)) / G * 1e3 > 1.0
    b, scl, ok, cross = acs.solve_with_poses(fc, poses, G)
    assert ok and max(abs(b[i] - o[i]) for i in range(3)) / G * 1e3 < 0.01
    for n, (i, j) in enumerate(((0, 1), (0, 2), (1, 2))):
        assert abs(cross[n] - S_CROSS[i][j]) < 2e-4
    # two poses of three: the six faces' fit, as it is
    del poses[(1, 2)]
    assert acs.solve_with_poses(fc, poses, G) == (b6, acs.solve(fc, G)[1], ok6, None)


def test_over_many_boards_the_poses_leave_only_the_noise():
    rng = random.Random(20261218)
    six_errs, nine_errs = [], []
    for _ in range(200):
        s = [[1 + rng.gauss(0, 0.004) if i == j else rng.gauss(0, 0.01) for j in range(3)] for i in range(3)]
        o = [rng.gauss(0, 15e-3 * G) for _ in range(3)]

        def noisy(v):
            return [x + rng.gauss(0, 0.05e-3 * G) for x in v]

        fc = {}
        for ax in range(3):
            for sg in (1, -1):
                t, az = math.radians(rng.uniform(0, 10)), rng.uniform(0, 2 * math.pi)
                u = [0.0, 0.0, 0.0]
                u[ax] = sg * math.cos(t)
                u[(ax + 1) % 3] = math.sin(t) * math.cos(az)
                u[(ax + 2) % 3] = math.sin(t) * math.sin(az)
                fc[(ax, sg)] = {"mean": noisy(cross_board(u, o, s))}
        poses = {p: {"mean": noisy(cross_board(posed(p, rng.uniform(27, 63), rng.uniform(-9.5, 9.5)), o, s))}
                 for p in acs.POSES}
        b6 = acs.solve(fc, G)[0]
        b, _, ok, _ = acs.solve_with_poses(fc, poses, G)
        assert ok
        six_errs += [abs(b6[i] - o[i]) / G * 1e3 for i in range(3)]
        nine_errs += [abs(b[i] - o[i]) / G * 1e3 for i in range(3)]
    p95 = lambda v: sorted(v)[int(len(v) * 0.95)]  # noqa: E731
    assert p95(six_errs) > 1.0
    assert p95(nine_errs) < 0.15 and max(nine_errs) < 0.4



# Faces 9.3 deg off square, each leaning its own way (toward axis, sign), and three poses each on its target near a
# corner: a set the screen keeps window by window, which the nine-window fit can barely solve.
WEAK_LEAN = {(0, 1): (1, -1), (0, -1): (2, -1), (1, 1): (2, 1), (1, -1): (0, -1), (2, 1): (0, -1), (2, -1): (1, -1)}
WEAK_POSES = {(0, 1): (28, 8.5, 1, -1), (0, 2): (62, 8.5, 1, -1), (1, 2): (62, 8.5, 1, 1)}


def signed_posed(pose, in_plane=45.0, level=0.0, sa=1, sb=1):
    u = posed(pose, in_plane, level)
    u[pose[0]] *= sa
    u[pose[1]] *= sb
    return u


def test_three_poses_that_cannot_separate_the_cross_talk_leave_the_six_faces_fit():
    """At 0.2 mg per window this set's nine-window offset is off by 3.9 mg rms (17 mg at worst), the six faces' by
    0.28 mg: gain 36, so the six faces' fit stands, and X-Z measured again square brings the nine windows back."""
    o = [0.0, 0.0, 0.0]
    fc = {}
    for (ax, sg), (k, lean) in WEAK_LEAN.items():
        u = [0.0, 0.0, 0.0]
        u[ax] = sg * math.cos(math.radians(9.3))
        u[k] = lean * math.sin(math.radians(9.3))
        fc[(ax, sg)] = {"mean": cross_board(u, o, S_CROSS)}
    assert all(acs.classify(f["mean"])[0] == "face" for f in fc.values())
    poses = {p: {"mean": cross_board(signed_posed(p, *v), o, S_CROSS)} for p, v in WEAK_POSES.items()}
    assert all(acs.classify(poses[p]["mean"])[:2] == ("pose", p) for p in acs.POSES)
    b6, s6, ok6 = acs.solve(fc, G)
    gain, redo = acs.pose_gain(fc, poses, b6)
    assert 35 < gain < 37 and redo == (0, 2)
    assert acs.solve_with_poses(fc, poses, G) == (b6, s6, ok6, None)
    poses[redo] = {"mean": cross_board(signed_posed(redo, 45, 0, 1, -1), o, S_CROSS)}
    assert acs.pose_gain(fc, poses, b6)[0] < 2.5
    off, _, converged, cross = acs.solve_with_poses(fc, poses, G)
    assert converged and cross is not None and max(abs(x) for x in off) < 1e-6
    # halfway on every pose and square faces: the gain is the faces' own, one
    square = {(ax, sg): {"mean": [G * sg if i == ax else 0.0 for i in range(3)]} for ax in range(3) for sg in (1, -1)}
    halfway = {p: {"mean": [G * x for x in posed(p)]} for p in acs.POSES}
    assert abs(acs.pose_gain(square, halfway, [0.0, 0.0, 0.0])[0] - 1.0) < 1e-9
