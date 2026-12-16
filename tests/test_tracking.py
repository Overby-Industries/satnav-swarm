import math
import random

import pytest

from satnav_swarm import (
    NavError, TrackFilter, position_covariance, screen_conjunctions, solve_position,
)
from satnav_swarm.linalg import add, norm, scale, sub

ANCHORS = [(0.0, 0.0, 0.0), (100.0, 0.0, 0.0), (0.0, 100.0, 0.0), (0.0, 0.0, 100.0), (80.0, 90.0, 70.0)]
SIGMA = 0.05  # km, range noise


def truth_at(t, p0=(30.0, 40.0, 20.0), v=(0.02, -0.01, 0.005)):
    return add(p0, scale(v, t))


def noisy_fix(rng, truth):
    ranges = [norm(sub(truth, a)) + rng.gauss(0, SIGMA) for a in ANCHORS]
    fix = solve_position(ANCHORS, ranges)
    return fix.position, position_covariance(ANCHORS, fix.position, SIGMA)


def test_position_covariance_matches_gdop():
    p = (37.0, 52.0, 18.0)
    fix = solve_position(ANCHORS, [norm(sub(p, a)) for a in ANCHORS])
    cov = position_covariance(ANCHORS, fix.position, 2.0)
    trace = cov[0][0] + cov[1][1] + cov[2][2]
    assert math.isclose(trace, (2.0 * fix.gdop) ** 2, rel_tol=1e-9)
    assert all(math.isclose(cov[i][j], cov[j][i]) for i in range(3) for j in range(3))


def test_position_covariance_rejects_coplanar():
    flat = [(0, 0, 0), (100, 0, 0), (0, 100, 0), (100, 100, 0)]
    with pytest.raises(NavError):
        position_covariance(flat, (50, 50, 0), 1.0)


def test_track_recovers_velocity_and_beats_single_fix():
    rng = random.Random(3)
    pos, cov = noisy_fix(rng, truth_at(0))
    trk = TrackFilter.from_fix(0.0, pos, cov, velocity_sigma_km_s=1.0)
    raw_err = []
    for k in range(1, 61):
        t = 10.0 * k
        pos, cov = noisy_fix(rng, truth_at(t))
        raw_err.append(norm(sub(pos, truth_at(t))))
        assert trk.update_position(t, pos, cov).accepted
    assert norm(sub(trk.velocity, (0.02, -0.01, 0.005))) < 5e-4
    # Filtered position is tighter than a typical single fix.
    raw_rms = math.sqrt(sum(e * e for e in raw_err) / len(raw_err))
    assert norm(sub(trk.position, truth_at(600.0))) < raw_rms
    assert trk.position_sigma_km() < raw_rms


def test_outlier_fix_is_gated_out():
    rng = random.Random(5)
    pos, cov = noisy_fix(rng, truth_at(0))
    trk = TrackFilter.from_fix(0.0, pos, cov)
    for k in range(1, 21):
        trk.update_position(10.0 * k, *noisy_fix(rng, truth_at(10.0 * k)))
    before = trk.position
    bad = add(truth_at(210.0), (10.0, 0.0, 0.0))  # 10 km off: wrong node or bad ranges
    res = trk.update_position(210.0, bad, cov)
    assert not res.accepted and res.nis > 16.27
    # Rejected fix moved the track only by prediction, not toward the outlier.
    assert norm(sub(trk.position, truth_at(210.0))) < 0.1
    assert trk.position != before  # it did predict forward in time


def test_range_only_updates_keep_tracking_with_two_anchors_in_view():
    rng = random.Random(11)
    pos, cov = noisy_fix(rng, truth_at(0))
    trk = TrackFilter.from_fix(0.0, pos, cov, velocity_sigma_km_s=0.05)
    # Never four anchors at once: two per epoch, rotating, so a snapshot
    # trilateration is impossible but the track still converges.
    for k in range(1, 301):
        t = 5.0 * k
        for a in (ANCHORS[k % 5], ANCHORS[(k + 2) % 5]):
            r = norm(sub(truth_at(t), a)) + rng.gauss(0, SIGMA)
            trk.update_range(t, a, r, SIGMA)
    assert norm(sub(trk.position, truth_at(1500.0))) < 0.1
    assert norm(sub(trk.velocity, (0.02, -0.01, 0.005))) < 1e-3


def test_bad_range_is_gated_out():
    rng = random.Random(2)
    pos, cov = noisy_fix(rng, truth_at(0))
    trk = TrackFilter.from_fix(0.0, pos, cov)
    for k in range(1, 21):
        trk.update_position(10.0 * k, *noisy_fix(rng, truth_at(10.0 * k)))
    r = norm(sub(truth_at(210.0), ANCHORS[1])) + 5.0
    assert not trk.update_range(210.0, ANCHORS[1], r, SIGMA).accepted


def test_out_of_order_measurement_rejected():
    trk = TrackFilter.from_fix(100.0, (0, 0, 0), [[1, 0, 0], [0, 1, 0], [0, 0, 1]])
    with pytest.raises(NavError):
        trk.predict(50.0)


def test_covariance_stays_symmetric_positive():
    rng = random.Random(9)
    pos, cov = noisy_fix(rng, truth_at(0))
    trk = TrackFilter.from_fix(0.0, pos, cov, accel_psd=1e-8)
    for k in range(1, 200):
        trk.update_range(2.0 * k, ANCHORS[k % 5],
                         norm(sub(truth_at(2.0 * k), ANCHORS[k % 5])) + rng.gauss(0, SIGMA), SIGMA)
        P = trk.P
        assert all(P[i][i] > 0 for i in range(6))
        assert all(P[i][j] == P[j][i] for i in range(6) for j in range(6))


def test_tracked_states_feed_conjunction_screen():
    rng = random.Random(4)
    # Two pods closing head-on; ranging only gives positions, the tracks give velocity.
    a_truth = lambda t: truth_at(t, (20.0, 50.0, 50.0), (0.05, 0.0, 0.0))
    b_truth = lambda t: truth_at(t, (80.0, 50.3, 50.0), (-0.05, 0.0, 0.0))
    tracks = {}
    for name, fn in (("A", a_truth), ("B", b_truth)):
        trk = TrackFilter.from_fix(0.0, *noisy_fix(rng, fn(0.0)))
        for k in range(1, 31):
            trk.update_position(5.0 * k, *noisy_fix(rng, fn(5.0 * k)))
        tracks[name] = trk.state()
    found = screen_conjunctions(tracks, threshold_km=1.0, horizon_s=3600, tier0_within_s=600)
    assert len(found) == 1 and found[0].tier == "tier0"
    # True CPA is at t = 600 s total, i.e. 450 s after the last fix at t = 150 s.
    assert abs(found[0].time_to_cpa_s - 450.0) < 30.0
