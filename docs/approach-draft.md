# Navigation Approach — Draft

Not a finalized design -- a starting point for the open questions in the
[README](../README.md).

```mermaid
flowchart LR
    subgraph Sensors["Per-vehicle sensors"]
        ST[Star tracker]
        OPT[Optical landmark imaging]
        RNG[Inter-vehicle ranging]
    end

    Sensors --> LOCAL[Local nav solution\ntrack filter over time]
    LOCAL --> OTF1[OTF-1 location report]
    LOCAL <--> PEERS[Nearby fleet members\nrelative ranging/formation-keeping]
    OTF1 --> COORD[starlifter-os fleet coordinator]
```

## Candidate techniques (needs real evaluation, not just listing)

| Technique | Good for | Limitation here |
|---|---|---|
| Star tracker + ephemeris | Absolute attitude, well-proven | Doesn't give position directly, needs pairing with another method |
| Optical landmark navigation | Position near a known body (asteroid, Moon) | Needs a pre-built landmark map; not available for a first arrival at a new target |
| Inter-vehicle ranging (radio/laser) | Relative positioning within the fleet | Needs at least one anchor with known absolute position |
| Earth-based tracking (DSN-style) | Absolute position ground truth | Light-delay makes it unusable for real-time control at belt distances |

## What a first demonstrator probably needs

Likely a minimum viable stack of star-tracker attitude + optical landmark
navigation once approaching a known target, with inter-vehicle ranging
reserved for once there's an actual multi-vehicle fleet to coordinate --
but this is a guess, not a decision. Real trade study needed before
committing.

## Filtering over time (built)

`satnav_swarm.tracking.TrackFilter` is the "local nav solution" box above
for the ranging leg: a 6-state constant-velocity Kalman filter.

- **Inputs:** whole position fixes from `solve_position` with their
  geometry-based covariance, or single ranges to any known anchor. The
  single-range path matters most in the belt, where four anchors in view at
  once is the exception.
- **Gating:** each measurement's normalized innovation squared is checked
  against a 99.9% chi-square point before it is used. Rejections are
  returned to the caller, so a Tier 0 consumer can see that the track is
  coasting rather than silently trusting it.
- **Tuning:** `accel_psd` is the one knob -- how much unmodelled
  acceleration to allow. A coasting pod wants it small; a thrusting
  Starlifter needs it raised, or better, its commanded thrust fed in as a
  control input (not built yet).

Still open for this leg: feeding commanded thrust in as a control input,
and whether tracks live per node or in one fleet-wide filter -- the same
centralization question as above.
