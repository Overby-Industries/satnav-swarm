"""Filtering over time: a constant-velocity Kalman filter per fleet node.

A single trilateration fix is a snapshot: position only, as noisy as that
moment's ranges and geometry. Tracking a node across many fixes gives two
things the snapshot can't:

- **Velocity.** `swarm.screen_conjunctions` needs (position, velocity) for
  every node, and ranging alone never measures velocity.
- **Coasting through gaps.** In the belt a node often sees fewer than four
  anchors. `update_range` folds in single ranges (an extended Kalman
  update), so one or two ranges still correct the track instead of being
  thrown away while `solve_position` waits for four.

Every measurement passes an innovation gate first: one that disagrees with
the track by more than `gate` (a chi-square threshold) is rejected and
reported, not absorbed, so one bad range or a wrong-node association can't
drag the track. That keeps the filter deterministic and inspectable, which
is what a Tier 0 consumer needs.

State is [x, y, z, vx, vy, vz] in km and km/s, in the shared fleet frame.
Pure Python, like the rest of the nav core.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .linalg import (
    Matrix, SingularMatrixError, Vec3, identity, inverse, mat_add, matmul,
    matvec, norm, sub, symmetrize, transpose,
)
from .trilateration import NavError

# Chi-square 99.9% points: a correct measurement fails the gate about once
# in a thousand updates.
GATE_3DOF = 16.27   # position fix (3 measured components)
GATE_1DOF = 10.83   # single range


@dataclass(frozen=True)
class UpdateResult:
    accepted: bool
    nis: float  # normalized innovation squared; compare with the gate


class TrackFilter:
    """Constant-velocity Kalman filter for one node.

    `accel_psd` is the power spectral density of the unmodelled acceleration
    (km^2/s^3). It sets how quickly the filter stops trusting its own
    velocity: small for a coasting pod, larger for one that is thrusting.
    """

    def __init__(
        self,
        t_s: float,
        position_km: Sequence[float],
        velocity_km_s: Sequence[float],
        covariance: Matrix,
        accel_psd: float = 1e-10,
    ) -> None:
        if accel_psd < 0:
            raise NavError("accel_psd must be non-negative")
        if len(covariance) != 6 or any(len(row) != 6 for row in covariance):
            raise NavError("covariance must be 6x6")
        self.t_s = float(t_s)
        self.x: List[float] = [*map(float, position_km), *map(float, velocity_km_s)]
        self.P: Matrix = [list(map(float, row)) for row in covariance]
        self.accel_psd = accel_psd

    @classmethod
    def from_fix(
        cls,
        t_s: float,
        position_km: Sequence[float],
        position_cov: Matrix,
        velocity_sigma_km_s: float = 1.0,
        accel_psd: float = 1e-10,
    ) -> "TrackFilter":
        """Start a track from one position fix with velocity unknown.

        `velocity_sigma_km_s` should be loose enough to cover any real
        velocity; the first few fixes pin it down.
        """
        if velocity_sigma_km_s <= 0:
            raise NavError("velocity sigma must be positive")
        p = [[0.0] * 6 for _ in range(6)]
        for i in range(3):
            for j in range(3):
                p[i][j] = float(position_cov[i][j])
            p[3 + i][3 + i] = velocity_sigma_km_s ** 2
        return cls(t_s, position_km, (0.0, 0.0, 0.0), p, accel_psd)

    # -- accessors -----------------------------------------------------------

    @property
    def position(self) -> Vec3:
        return (self.x[0], self.x[1], self.x[2])

    @property
    def velocity(self) -> Vec3:
        return (self.x[3], self.x[4], self.x[5])

    def state(self) -> Tuple[Vec3, Vec3]:
        """(position, velocity): the shape `screen_conjunctions` takes."""
        return self.position, self.velocity

    def position_sigma_km(self) -> float:
        """1-sigma 3D position uncertainty (sqrt of the position trace)."""
        return (self.P[0][0] + self.P[1][1] + self.P[2][2]) ** 0.5

    # -- time update ---------------------------------------------------------

    def predict(self, t_s: float) -> None:
        """Propagate the state and covariance forward to `t_s`."""
        dt = t_s - self.t_s
        if dt < 0:
            raise NavError("measurement is older than the track; out-of-order input")
        if dt == 0:
            return
        f = identity(6)
        for i in range(3):
            f[i][3 + i] = dt
        q = [[0.0] * 6 for _ in range(6)]
        qa = self.accel_psd
        for i in range(3):
            q[i][i] = qa * dt ** 3 / 3.0
            q[i][3 + i] = q[3 + i][i] = qa * dt ** 2 / 2.0
            q[3 + i][3 + i] = qa * dt
        self.x = matvec(f, self.x)
        self.P = symmetrize(mat_add(matmul(matmul(f, self.P), transpose(f)), q))
        self.t_s = float(t_s)

    # -- measurement updates -------------------------------------------------

    def _update(self, h: Matrix, innovation: List[float], r: Matrix, gate: float) -> UpdateResult:
        ph_t = matmul(self.P, transpose(h))
        s = mat_add(matmul(h, ph_t), r)
        try:
            s_inv = inverse(s)
        except SingularMatrixError as exc:
            raise NavError("innovation covariance is singular") from exc
        nis = sum(innovation[i] * s_inv[i][j] * innovation[j]
                  for i in range(len(innovation)) for j in range(len(innovation)))
        if nis > gate:
            return UpdateResult(False, nis)
        k = matmul(ph_t, s_inv)
        dx = matvec(k, innovation)
        self.x = [a + b for a, b in zip(self.x, dx)]
        # Joseph form: (I-KH) P (I-KH)^T + K R K^T stays symmetric and
        # positive definite even with rounding, which the short form doesn't.
        ikh = [[(1.0 if i == j else 0.0) - sum(k[i][m] * h[m][j] for m in range(len(h)))
                for j in range(6)] for i in range(6)]
        self.P = symmetrize(mat_add(
            matmul(matmul(ikh, self.P), transpose(ikh)),
            matmul(matmul(k, r), transpose(k)),
        ))
        return UpdateResult(True, nis)

    def update_position(
        self,
        t_s: float,
        position_km: Sequence[float],
        position_cov: Matrix,
        gate: Optional[float] = GATE_3DOF,
    ) -> UpdateResult:
        """Fuse a position fix (e.g. from `solve_position`) taken at `t_s`.

        `position_cov` is its 3x3 covariance; `trilateration.position_covariance`
        builds it from the fix's anchor geometry. Pass `gate=None` to accept
        unconditionally.
        """
        self.predict(t_s)
        h = [[1.0 if j == i else 0.0 for j in range(6)] for i in range(3)]
        innov = [position_km[i] - self.x[i] for i in range(3)]
        return self._update(h, innov, [list(row) for row in position_cov],
                            float("inf") if gate is None else gate)

    def update_range(
        self,
        t_s: float,
        anchor_km: Sequence[float],
        range_km: float,
        range_sigma_km: float,
        gate: Optional[float] = GATE_1DOF,
    ) -> UpdateResult:
        """Fuse one range to an anchor at a known position (EKF update).

        Usable when fewer than four anchors are in view: each range corrects
        the track along its own line of sight.
        """
        if range_sigma_km <= 0:
            raise NavError("range sigma must be positive")
        self.predict(t_s)
        d = sub(self.position, anchor_km)
        dist = norm(d)
        if dist < 1e-9:
            raise NavError("track sits on the anchor; range direction undefined")
        h = [[d[0] / dist, d[1] / dist, d[2] / dist, 0.0, 0.0, 0.0]]
        return self._update(h, [range_km - dist], [[range_sigma_km ** 2]],
                            float("inf") if gate is None else gate)
