# B4 F1 red-light observation limitation

Status: **unresolved observation defect; the B4 F1 connector is not released.**

## Geometry

- Approach: `G_H_4_A_B:F1`, west-to-east, lane centre y = 155.25 m.
- B4 W signal: one physical head only at `(-172.038, 164.448)`, facing west
  (`traffic_light_positions.json`, `name_prefix TL_B4_W`).
- Painted stop line used by the verified matcher: `(-182.42, 150.0)`.
- At the stop line the ego reference is at the line; the front is 3.6775 m
  beyond it. The head is about 6.7 m ahead of the front and 9.2 m to the left,
  an angle of about 54 degrees from the heading axis.
- The camera field of view is 1.0 rad, so the half-angle is 28.6 degrees. The
  head is outside the camera field at the F1 stop position.

## Consequence

The red is latched from a farther observation where the head is inside the
field. Once stopped at the line, the ego cannot see the head again, so a later
green cannot be observed. The bounded legal wait expires and the run stops.
This is not a green-release bug in the stop-line contract and it is not fixed
by changing the probe start lane.

The B4 F2 probe uses a different entry lane and does not demonstrate F1.  F2
is released as a separate connector with its own probe evidence.  F1 is marked
`unsupported_observation` in `validation_matrix.json`; it is not
`drive_verified` and is not route-enabled.

## Why no workaround was used

- No timeout release, fixed green, map-colour fallback, direction exemption or
  moved stop line is used.
- The existing B4 W logical signal has no second physical head, so the
  same-signal sibling-head rule has nothing to associate.
- A real fix needs a visible second head for the W approach (a world/scene
  change with a new world hash chain), or a sensor/observer change that can
  reliably observe the existing head at the F1 stop position.  Neither is
  implemented in this delivery.
