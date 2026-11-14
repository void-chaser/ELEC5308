import math

# quintic lateral profile of BasicPlanner lane change: offset(u) = 3.5 * (10u^3-15u^4+6u^5)
def smooth(u): return 10*u**3 - 15*u**4 + 6*u**5

# _obstacle_overlaps_path default 1.75 (basic_planner.py:1710) + obstacle_lane_margin_m 0.35 (70)
half = 1.75 + 0.35
lo, hi = 0.0, 1.0
for _ in range(80):
    mid = (lo+hi)/2
    if 3.5*smooth(mid) < half: lo = mid
    else: hi = mid
u = (lo+hi)/2
prefix = 3.0         # ego starts 3 m before from_waypoint (generate_issue22_city_matrix.py)
travel = prefix + 25.0*u

# Static extents from the R2025a PROTOs, rear axle at the node origin:
#   BmwX5.proto             boundingObject x max 3.6775 (front bumper)
#   ToyotaPriusSimple.proto boundingObject x min -0.70 (rear bumper)
EGO_FRONT_OVERHANG_M = 3.6775
PRIUS_REAR_OVERHANG_M = 0.70

print('half width', half, 'u', round(u,4), 'lateral', round(3.5*smooth(u),3))
print('forward travel before actor leaves corridor', round(travel,2))
print('required bumper gap if actor stays ahead', round(5.0+travel,2))
print('required centre gap', round(5.0+travel+EGO_FRONT_OVERHANG_M+PRIUS_REAR_OVERHANG_M,4))
