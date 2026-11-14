"""Route-relevant Webots traffic signals and authored zebra stop lines.

Only used by the Webots city/test controller. This is *not* the colour
classifier: HSV still supplies red/yellow/green; known-world geometry is
used to reject other approaches and to bind the correct stop line.

Map signals come from controllers/city_traffic_lights/traffic_light_positions.json.
Each logical inbound approach owns one stable site ID and one or more physical
heads. position is the primary head; heads lists every physical head and its
world node name. Road marking measurements come from tools/generate_grid_roads.py
and are stored alongside the signals, rather than inferred from pole placement.
The checked-in layout is derived from the committed world with
tools/extract_traffic_light_layout.py.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import replace
from pathlib import Path

from group2_autonomy.core import ImageFrame, PerceptionResult, VehicleState

DEFAULT_LAYOUT = (
    Path(__file__).resolve().parent.parent
    / "city_traffic_lights" / "traffic_light_positions.json"
)
#: Acceptance-only layout override for a derived world that adds a physical
#: head.  The normal launcher strips it; the production layout is the default.
LAYOUT_ENV = "CITY_TRAFFIC_LAYOUT"


def layout_path(environ=None) -> Path:
    """Return the layout for this process, honouring the acceptance override."""
    environ = environ or os.environ
    override = str(environ.get(LAYOUT_ENV) or "").strip()
    return Path(override) if override else DEFAULT_LAYOUT


OUTWARD = {"N": (0.0, 1.0), "S": (0.0, -1.0),
           "E": (1.0, 0.0), "W": (-1.0, 0.0)}
LAMP_HEIGHTS_M = {
    "red": 4.978, "yellow": 4.408, "amber": 4.408,
    "orange": 4.408, "green": 3.838,
}
# A matched map signal must face the approaching ego, not a cross road.
MIN_HEADING_DOT = math.cos(math.radians(20.0))
MAX_STOP_LOOKAHEAD_M = 120.0
# This tolerance is used only to reassociate a confirmed GREEN with a map
# head that *previously emitted an associated RED*. Other red/green signals
# still use the original tight projection gate.
RECOVERY_MARGIN_X_FRAC = 0.055
RECOVERY_MARGIN_Y_FRAC = 0.12
# Red bulb projection in the recorded 1280p Webots input is commonly 30-40
# pixels horizontally outside the YOLO housing box. With 1.8% margin the
# red was classified but discarded until the car reached the zebra crossing.
# Bounded horizontal compensation is only used for unambiguous sites facing
# the ego approach. Keep the original tight vertical bound: the pole's bulb
# elevation and the bbox must still agree.
RED_MARGIN_X_FRAC = 0.05
MAX_RED_ASSOCIATION_AGE_S = 45.0
# Maintain the physical lamp identity during the full approach / light
# cycle. Expiring it after 3 s previously let an unrelated cross-road GREEN
# bypass the same-physical-track gate and alias an already latched RED.
PHYSICAL_RED_TRACK_HISTORY_S = 45.0
# An old independent RED crop is not a perpetual veto of a SAME-track GREEN.
# Keep the 45 s source history to reject foreign GREEN tracks, but only
# contemporaneous independent RED groups can raise a physical conflict.
PHYSICAL_RED_CONFLICT_ACTIVE_S = 1.25
# A cached RED may only be released by a real detector observation, not a
# low-confidence colour guess or an untracked crop.
MIN_GREEN_AUTHORIZATION_CONFIDENCE = 0.3
DEBUG_INTERVAL_S = 1.5


class CityTrafficLightMatcher:
    """Associate confirmed lamp colour with one map-facing inbound approach.

    The same map site keeps a stable ID even when YOLO loses/reacquires a
    bounding box. Unknown/unassociated detections do not acquire a distance
    and cannot create a new red stop.

    An already cached red remains restrictive unless the *same* map signal
    is visually confirmed green. Camera dropouts do not grant permission.
    """

    def __init__(self, layout: dict) -> None:
        marking = layout["road_markings"]
        # Distance measured FROM junction centre along the outbound arm.
        # Zebra: [25.70, 29.60]. Stop stripe: [31.90, 32.42].
        # Use OUTER edge of stripe (farther from intersection). Planner then
        # removes the front overhang and leaves an additional 1 m stand-off.
        self.stop_outer_m = sum(float(marking[k]) for k in (
            "junction_reach_m", "zebra_setback_m", "zebra_length_m",
            "stop_line_gap_m", "stop_line_width_m"
        ))
        self.zebra_far_m = sum(float(marking[k]) for k in (
            "junction_reach_m", "zebra_setback_m", "zebra_length_m"
        ))
        if self.stop_outer_m <= self.zebra_far_m + 0.5:
            raise ValueError("stop line must be outside the zebra crossing")

        self.sites: list[dict] = []
        self._phase_offsets = {
            signal["name_prefix"]: float(junction["offset_s"])
            for junction in layout["junctions"]
            for signal in junction["signals"]
        }
        # Stable map IDs seen as confirmed RED in this simulation episode.
        # Never associate a green to one without prior red evidence.
        self._red_sites: dict[int, float] = {}
        # Short-lived observations keyed by the camera's *physical* IoU
        # tracker ID (not by map site). Only a previously map-verified RED
        # may teach the local pixel offset for that physical lamp.
        self._visual_red_tracks: dict[int, dict] = {}
        self._visual_green_votes: dict[int, dict] = {}
        # Independent multi-frame evidence for a GREEN on a *sibling* head
        # of an already latched logical signal. Keyed by (site_id, head_id),
        # not by the transient camera tracker, so tracker churn does not
        # erase the confirmation or migrate it to another head.
        self._mapped_head_green_votes: dict[tuple[int, str], dict] = {}
        # A second camera head may show the same approach phase although the
        # city map stores only one representative pole for the stop line.
        # Pair it only while both heads visibly show the same YELLOW phase.
        self._paired_approach_heads: dict[int, dict] = {}
        self._paired_green_votes: dict[int, dict] = {}
        # D3: two different physical lamp crops can coexist, with the real
        # ego GREEN much closer to its projection than a crossing RED.
        # Require multi-frame pair evidence before overriding an erroneously
        # red-associated map ID. Track rejected cross RED identities so they
        # cannot immediately re-latch the same approach after release.
        self._competing_green_votes: dict[int, dict] = {}
        self._disputed_cross_red_tracks: dict[int, dict] = {}
        self.debug = False
        self._last_debug_at = float("-inf")
        self._last_debug_signature = None
        # Observation clock used only to detect a rewound/restarted episode.
        # Equal timestamps are the SAME frame: repeated apply() calls and
        # diagnostic re-entry must not become extra confirmation frames.
        self._latest_frame_time: float | None = None
        head_ids: set[str] = set()
        for junction in layout["junctions"]:
            cx, cy = (float(v) for v in junction["center"])
            for signal in junction["signals"]:
                arm = signal["approach"]
                ux, uy = OUTWARD[arm]
                primary = (float(signal["position"][0]),
                           float(signal["position"][1]))
                configured_heads = signal.get("heads")
                if configured_heads is None:
                    # Legacy single-head layout: position is the one head.
                    configured_heads = [{
                        "head_id": signal["name_prefix"],
                        "node_name": "traffic_light_" + signal["name_prefix"],
                        "position": list(signal["position"]),
                        "facing_rad": float(signal.get("facing_rad", 0.0)),
                    }]
                heads = []
                for index, head in enumerate(configured_heads):
                    hx, hy = (float(v) for v in head["position"][:2])
                    head_id = str(head["head_id"])
                    if head_id in head_ids:
                        raise ValueError("duplicate physical signal head: " + head_id)
                    head_ids.add(head_id)
                    heads.append({
                        "head_id": head_id,
                        "node_name": head.get("node_name"),
                        "position": (hx, hy),
                        "facing_rad": float(head.get("facing_rad", 0.0)),
                        "index": index,
                    })
                if not heads:
                    raise ValueError("signal has no physical heads: "
                                     + signal["name_prefix"])
                if not primary == heads[0]["position"]:
                    raise ValueError(
                        "signal position must equal its primary head: "
                        + signal["name_prefix"]
                    )
                # Each *logical* site has a globally stable map identity; not
                # a transient computer-vision tracking ID and not a physical
                # head index. Adding a second head never renumbers another
                # approach.
                self.sites.append({
                    "id": 1000 + len(self.sites),
                    "name": signal["name_prefix"],
                    "arm": arm,
                    # pole keeps its historical meaning: primary head.
                    "pole": primary,
                    "heads": tuple(heads),
                    "stop": (cx + ux * self.stop_outer_m,
                             cy + uy * self.stop_outer_m),
                    "heading": (-ux, -uy),
                })

    def expected_approach_phase(self, state: VehicleState) -> dict | None:
        """Diagnose the city controller's deterministic phase, never control motion.

        This is a Webots simulation-only reference, not permission to move.
        The actual planner must still rely on independently verified perception.
        """
        if not self.sites or not math.isfinite(float(state.timestamp)):
            return None
        hx, hy = math.cos(state.heading_rad), math.sin(state.heading_rad)
        candidates = []
        for site in self.sites:
            sx, sy = site["stop"]
            dx, dy = sx - state.position[0], sy - state.position[1]
            distance = dx * hx + dy * hy
            lateral = -dx * hy + dy * hx
            # Sites on parallel roads can have the same forward distance.
            # The old diagnostic incorrectly chose C4 while driving at C2.
            if (0 < distance < MAX_STOP_LOOKAHEAD_M
                    and abs(lateral) <= 16.0
                    and hx * site["heading"][0] + hy * site["heading"][1]
                    >= MIN_HEADING_DOT):
                candidates.append((distance, site))
        if not candidates:
            return None
        distance, site = min(candidates, key=lambda item: item[0])
        # The coordinator reads the same override, so the diagnostic schedule
        # describes the LEDs this run actually drives. The colour is recorded
        # only; it is never a permission to drive.
        config_path = Path(
            os.environ.get("CITY_TRAFFIC_CONFIG")
            or DEFAULT_LAYOUT.with_name("traffic_light_config.json")
        )
        # Keep this strictly diagnostic and fail closed if the config is absent.
        try:
            config = json.loads(config_path.read_text(encoding="utf-8"))
            ns = float(config["north_south_green_s"])
            ew = float(config["east_west_green_s"])
            yellow = float(config["yellow_s"])
            clearance = float(config["all_red_s"])
            offset = self._phase_offsets[site["name"]]
            phase = (float(state.timestamp) + offset
                     + float(config.get("initial_phase_offset_s", 0))) % (
                         ns + yellow + clearance + ew + yellow + clearance
                     )
        except (OSError, KeyError, TypeError, ValueError, ZeroDivisionError):
            return None
        if phase < ns:
            ns_colour, ew_colour = "green", "red"
        elif phase < ns + yellow:
            ns_colour, ew_colour = "yellow", "red"
        elif phase < ns + yellow + clearance:
            ns_colour, ew_colour = "red", "red"
        elif phase < ns + yellow + clearance + ew:
            ns_colour, ew_colour = "red", "green"
        elif phase < ns + yellow + clearance + ew + yellow:
            ns_colour, ew_colour = "red", "yellow"
        else:
            ns_colour, ew_colour = "red", "red"
        return {
            "site": site["name"],
            "distance_m": round(distance, 2),
            "expected_colour": ns_colour if site["arm"] in ("N", "S") else ew_colour,
            "cross_colour": ew_colour if site["arm"] in ("N", "S") else ns_colour,
        }

    @classmethod
    def from_file(cls, path: Path | None = None) -> CityTrafficLightMatcher:
        if path is None:
            path = layout_path()
        return cls(json.loads(path.read_text(encoding="utf-8")))

    @staticmethod
    def _green_authorized(condition) -> bool:
        """Common gate for every green association or release path.

        A green below the established confidence floor, or a stale green,
        cannot acquire a map identity, vote in competing/paired recovery, or
        contradict a verified red. The gate is independent of whether the
        45 s red-history cache still exists, so expiry cannot widen it.
        """
        if (str(getattr(condition, "state", "")).lower() != "green"
                or not getattr(condition, "is_fresh", True)):
            return False
        try:
            confidence = float(getattr(condition, "confidence", 1.0))
        except (TypeError, ValueError):
            return False
        return (math.isfinite(confidence)
                and confidence >= MIN_GREEN_AUTHORIZATION_CONFIDENCE)

    def _advance_confirmation(
        self,
        store: dict,
        key,
        timestamp: float,
        identity: dict,
        max_gap_s: float,
        *,
        commit: bool = True,
    ) -> dict:
        """Advance one multi-frame confirmation counter by at most one frame.

        A repeated observation at the *same* timestamp -- a second apply() of
        one frame, a diagnostic query that reads through the control path, or
        a second tracker on the same physical lamp -- returns the stored
        record unchanged. It is neither a new confirmation frame nor a reason
        to discard the votes already collected.

        A changed identity, a rewound clock or an observation gap longer than
        max_gap_s starts a new episode with exactly one confirmation, so an
        old count can never be borrowed by a new episode. commit=False is the
        read-only mode: the returned record describes the decision that the
        committed state would produce, but the store is not modified.
        """
        previous = store.get(key)
        if previous is not None:
            same_identity = all(
                previous.get(name) == value for name, value in identity.items()
            )
            if same_identity and previous["last_time"] == timestamp:
                return previous
            if (
                same_identity
                and previous["last_time"] < timestamp
                and timestamp - previous["last_time"] <= max_gap_s
            ):
                record = dict(previous, last_time=timestamp,
                              count=previous["count"] + 1)
                if commit:
                    store[key] = record
                return record
        record = dict(identity, first_time=timestamp, last_time=timestamp,
                      count=1)
        if commit:
            store[key] = record
        return record

    @staticmethod
    def _camera(frame: ImageFrame):
        camera = frame.camera_info
        if camera is None or camera.get("projection_model") != "perspective":
            return None
        try:
            height = float(camera["camera_height_m"])
            pitch = float(camera["camera_pitch_rad"])
            hfov = float(camera["horizontal_fov_rad"])
            vfov = float(camera["vertical_fov_rad"])
            forward_offset = float(camera.get("camera_forward_offset_m", 0.0))
        except (KeyError, TypeError, ValueError, OverflowError):
            return None
        if (
            not all(map(math.isfinite, (height, pitch, hfov, vfov, forward_offset)))
            or not 0.0 < hfov < math.pi or not 0.0 < vfov < math.pi
            or height <= 0 or forward_offset < 0
        ):
            return None
        h, w = frame.image.shape[:2]
        return (w, h,
                w / (2.0 * math.tan(hfov / 2.0)),
                h / (2.0 * math.tan(vfov / 2.0)),
                height, pitch, forward_offset)

    def _candidate_geometry(self, state: VehicleState, frame: ImageFrame,
                            condition):
        """Return image-projected approach sites and the detector rectangle."""
        if condition.state.lower() not in LAMP_HEIGHTS_M or condition.bounding_box is None:
            return None, "missing_colour_or_box"
        camera = self._camera(frame)
        if camera is None:
            return None, "missing_camera_calibration"
        w, h, fx, fy, cam_height, cam_pitch, cam_forward = camera
        hx, hy = math.cos(state.heading_rad), math.sin(state.heading_rad)
        if not all(map(math.isfinite, (*state.position, state.timestamp, hx, hy))):
            return None, "invalid_vehicle_pose"
        try:
            x1, y1, x2, y2 = map(float, condition.bounding_box)
        except (TypeError, ValueError, OverflowError):
            return None, "invalid_bbox"
        if not all(map(math.isfinite, (x1, y1, x2, y2))) or x1 >= x2 or y1 >= y2:
            return None, "invalid_bbox"
        above = LAMP_HEIGHTS_M[condition.state.lower()] - cam_height
        if above <= 0:
            return None, "lamp_below_camera"
        projected = []
        for site in self.sites:
            heading_dot = hx * site["heading"][0] + hy * site["heading"][1]
            sx, sy = site["stop"]
            stop_forward = (sx - state.position[0]) * hx + (sy - state.position[1]) * hy
            eligible = (
                heading_dot >= MIN_HEADING_DOT
                and 0.0 < stop_forward < MAX_STOP_LOOKAHEAD_M
            )
            # One logical site can own several physical heads. Project each
            # head independently so a sibling head can be matched on its own
            # geometry; never invent a second logical site for it.
            for head in site["heads"]:
                px, py = head["position"]
                dx, dy = px - state.position[0], py - state.position[1]
                forward = dx * hx + dy * hy - cam_forward
                lateral = -dx * hy + dy * hx
                if forward <= 1.0:
                    continue
                u = w / 2.0 - fx * lateral / forward
                v = h / 2.0 - fy * math.tan(math.atan2(above, forward) + cam_pitch)
                if not all(map(math.isfinite, (u, v))):
                    continue
                dx_pixels = max(x1 - u, 0.0, u - x2)
                dy_pixels = max(y1 - v, 0.0, v - y2)
                projected.append({
                    "site": site,
                    "head": head,
                    "eligible": eligible,
                    "distance": stop_forward,
                    "pixel": (u, v),
                    "edge_error_px": (dx_pixels, dy_pixels),
                    "bbox": (x1, y1, x2, y2),
                })
        return (w, h, projected), "no_forward_facing_site" if not projected else "projected"

    @staticmethod
    def _pick_unique(candidates, margin_x: float, margin_y: float):
        """Pick one physical head without treating same-site heads as rivals.

        Several heads of the same inbound approach may project near one
        detection. They are the same logical signal, so choosing either one
        is a site-identity decision, not a cross-approach ambiguity. A
        different logical site within the tie window is still rejected.
        """
        ranked = []
        for item in candidates:
            dx, dy = item["edge_error_px"]
            if dx > margin_x or dy > margin_y:
                continue
            score = (dx / margin_x) ** 2 + (dy / margin_y) ** 2
            head = item.get("head") or {}
            ranked.append((score, item["site"]["id"],
                           head.get("index", 0), item))
        ranked.sort(key=lambda entry: (entry[0], entry[1], entry[2]))
        if not ranked:
            return None
        best = ranked[0]
        for score, site_id, _head_index, _item in ranked[1:]:
            if site_id == best[1]:
                continue
            if score - best[0] < 0.5:
                return None
            break
        return best[3]

    @staticmethod
    def _head_of(item: dict) -> dict:
        """Return the projected head, tolerating legacy mocked candidates."""
        head = item.get("head")
        if head is not None:
            return head
        site = item["site"]
        return {
            "head_id": site.get("name", "unknown"),
            "index": 0,
            "position": site.get("pole"),
        }

    @staticmethod
    def _match(site: dict, distance: float, head: dict | None = None):
        """Return a site match carrying the chosen physical head.

        The site dict is copied so a caller cannot mutate shared layout state.
        The physical head is attached only to the returned match; the
        logical site ID remains site["id"].
        """
        result = dict(site)
        result["head"] = head
        return (result, distance)

    def matching_site_detail(
        self,
        state: VehicleState,
        frame: ImageFrame,
        condition,
        *,
        record: bool = True,
    ):
        """Return (match, diagnostic), with conservative site association.

        A RED can tolerate a small *horizontal-only* detector-box projection
        error when one map site uniquely faces the ego approach. Its vertical
        gate remains strict. The wider GREEN recovery additionally requires
        that this precise map site was previously confirmed RED.

        record=True is the control path used by apply(): only a genuinely new
        observation frame may advance a green confirmation vote, and a
        repeated call for the same frame is idempotent. record=False is the
        read-only diagnostic path; it never writes matcher state.
        """
        geo, status = self._candidate_geometry(state, frame, condition)
        info = {
            "colour": condition.state, "reason": status,
            "bbox": condition.bounding_box,
        }
        if condition.state.lower() == "green" and not self._green_authorized(condition):
            info["reason"] = "green_below_authorization_gate"
            return None, info
        if geo is None:
            return None, info
        w, h, all_projected = geo
        # Only GREEN can authorize releasing a cached RED. Therefore a GREEN
        # must prove which bulb is illuminated; its housing box alone is not
        # enough when a cross-road signal overlaps the detection.
        #
        # RED/YELLOW are STOP constraints, not clearance permission. Requiring
        # a tightly projected lit pixel for them caused real RED detections
        # to be discarded when camera calibration or bulb geometry drifted.
        # Keep their established conservative bbox association and ambiguous
        # current-approach fallback further below, so a visible RED still
        # produces a braking distance instead of silently becoming UNKNOWN.
        lit = condition.signal_lit_pixel
        if lit is not None and condition.state.lower() == "green":
            lx, ly = lit
            # The illuminated bulb must identify one *physical* head. A wide
            # housing may cover several heads; only the actual bulb pixel is
            # allowed to choose between them.
            margin_x, margin_y = max(5.0, w * 0.06), max(6.0, h * 0.10)
            ranked_lit = []
            for item in all_projected:
                # Distant junction lamps compress toward the horizon and can
                # appear closer in pixels than the real lamp of the imminent
                # stop line. Compare ego and cross-road lamps only within the
                # same bounded forward planning horizon. Cross-approach lamps
                # at the imminent intersection remain eligible for a veto.
                if not 0.0 < item["distance"] < MAX_STOP_LOOKAHEAD_M:
                    continue
                dx = abs(item["pixel"][0] - lx)
                dy = abs(item["pixel"][1] - ly)
                if dx <= margin_x and dy <= margin_y:
                    score = (dx / margin_x) ** 2 + (dy / margin_y) ** 2
                    ranked_lit.append((score, item["site"]["id"],
                                       self._head_of(item)["index"], item))
            ranked_lit.sort(key=lambda entry: (entry[0], entry[1], entry[2]))
            info["lit_pixel_px"] = (round(lx, 1), round(ly, 1))
            if not ranked_lit:
                info["reason"] = "green_lit_pixel_outside_all_map_lamps"
                return None, info
            best_score, _, _, chosen_lit = ranked_lit[0]
            chosen_site = chosen_lit["site"]
            chosen_head = self._head_of(chosen_lit)
            info["nearest_site"] = chosen_site["name"]
            info["nearest_map_id"] = chosen_site["id"]
            info["nearest_head"] = chosen_head["head_id"]
            info["lit_error_px"] = (
                round(abs(chosen_lit["pixel"][0] - lx), 1),
                round(abs(chosen_lit["pixel"][1] - ly), 1),
            )
            if not chosen_lit["eligible"]:
                info["reason"] = "green_lit_pixel_matches_cross_approach"
                return None, info
            # The observed crop must also geometrically cover the chosen
            # physical head (within bounded detector jitter). Otherwise a
            # distant junction's tiny detection could falsely borrow the
            # nearer stop-line identity after the horizon filter.
            x1, y1, x2, y2 = info["bbox"]
            pu, pv = chosen_lit["pixel"]
            edge_x = max(x1 - pu, 0.0, pu - x2)
            edge_y = max(y1 - pv, 0.0, pv - y2)
            if edge_x > max(5.0, w * 0.035) or edge_y > max(6.0, h * 0.06):
                info["reason"] = "green_lit_pixel_ego_projection_outside_detection"
                return None, info
            # A different logical signal at a comparable score is still a
            # hard ambiguity. Other heads of the SAME site are one signal and
            # must not be turned into a cross-approach rejection.
            for score, site_id, _head_index, _item in ranked_lit[1:]:
                if site_id == chosen_site["id"]:
                    continue
                if score <= best_score + 0.20:
                    info["reason"] = "green_lit_pixel_ambiguous"
                    return None, info
                break
            # Red evidence for the chosen logical signal. Only an eligible
            # approach (and its own heads) can trigger the same-signal release
            # path; a green on another entry is not clearance for this latch.
            active_red_sites = {
                item["site"]["id"] for item in all_projected
                if item["eligible"]
                and 0.0 < item["distance"] <= 45.0
                and item["site"]["id"] in self._red_sites
            }
            if active_red_sites:
                if chosen_site["id"] not in active_red_sites:
                    info["reason"] = "green_not_same_physical_red_track"
                    return None, info
                try:
                    confidence = float(condition.confidence)
                except (TypeError, ValueError):
                    confidence = 0.0
                if (not math.isfinite(confidence)
                        or confidence < MIN_GREEN_AUTHORIZATION_CONFIDENCE):
                    info["reason"] = "green_low_confidence_for_release"
                    return None, info
                source_id = condition.signal_track_id
                if source_id is None:
                    # A cached red can only be released by a detection with a
                    # stable physical tracker identity.
                    info["reason"] = "green_release_without_tracker"
                    return None, info
                primary_head_id = chosen_site["heads"][0]["head_id"]

                def record_head_id(record):
                    # Records written before multi-head support (and synthetic
                    # fixtures) belong to the primary head.
                    return record.get("head_id") or primary_head_id

                site_red = [
                    (track_id, record)
                    for track_id, record in self._visual_red_tracks.items()
                    if record["map_id"] == chosen_site["id"]
                    and 0.0 <= frame.timestamp - record["time"]
                    <= PHYSICAL_RED_TRACK_HISTORY_S
                ]
                chosen_head_red = [
                    (track_id, record) for track_id, record in site_red
                    if record_head_id(record) == chosen_head["head_id"]
                ]
                if chosen_head_red:
                    # Same physical head: keep the strict same-track gate
                    # (verified red tracker, housing, calibrated bulb offset).
                    record = self._visual_red_tracks.get(source_id)
                    if (
                        record is None
                        or record_head_id(record) != chosen_head["head_id"]
                        or record["map_id"] != chosen_site["id"]
                        or not 0.0 <= frame.timestamp - record["time"]
                        <= PHYSICAL_RED_TRACK_HISTORY_S
                    ):
                        info["reason"] = "green_not_same_physical_red_track"
                        return None, info
                    own = chosen_lit
                    physical_group = record.get("physical_group", source_id)
                    if any(
                        other_record["map_id"] == own["site"]["id"]
                        and record_head_id(other_record)
                        == chosen_head["head_id"]
                        and other_record.get("physical_group", other_id)
                        != physical_group
                        # Historical detector-ID splits remain in red history
                        # to block foreign green tracks, but a stale second
                        # group must not veto the current authenticated lamp
                        # once that same physical track actually turns green.
                        and 0.0 <= frame.timestamp - other_record["time"]
                        <= PHYSICAL_RED_CONFLICT_ACTIVE_S
                        for other_id, other_record in self._visual_red_tracks.items()
                    ):
                        info["reason"] = "green_conflicting_physical_red_tracks"
                        return None, info
                    offset_x, offset_y = record["offset_px"]
                    expected_x = own["pixel"][0] + offset_x
                    expected_y = own["pixel"][1] + offset_y
                    error_x = abs(lx - expected_x)
                    error_y = abs(ly - expected_y)
                    info["lit_error_px"] = (round(error_x, 1), round(error_y, 1))
                    x1, y1, x2, y2 = condition.bounding_box
                    # At the stop line the same tracked housing can shift and
                    # grow dramatically relative to its last RED observation.
                    # Authenticate the physical tracker against its previously
                    # map-verified RED, require the GREEN bulb inside the lower
                    # part of its own current housing, and collect consecutive
                    # fresh observations. An unrelated/crossing tracker cannot
                    # borrow this history.
                    gh = y2 - y1
                    green_relative_y = ((ly - y1) / gh if gh > 0 else -1)
                    if not (
                        x1 <= lx <= x2
                        and y1 <= ly <= y2
                        and 0.53 <= green_relative_y <= 0.98
                        and 0.0 <= frame.timestamp - record["time"]
                        <= PHYSICAL_RED_TRACK_HISTORY_S
                    ):
                        info["reason"] = "green_not_in_authenticated_track_housing"
                        if record:
                            self._visual_green_votes.pop(source_id, None)
                        return None, info
                    info["same_track_housing_green"] = True
                    # The RED-derived pixel offset belongs to one physical
                    # lamp. A cross lamp actually inside a wide YOLO housing
                    # box still vetoes release.
                    cross_box_margin_x = max(5.0, w * 0.025)
                    cross_box_margin_y = max(6.0, h * 0.055)
                    if any(
                        not other["eligible"]
                        and other["site"]["id"] != own["site"]["id"]
                        and abs(other["distance"] - own["distance"]) <= 40.0
                        and other["edge_error_px"][0] <= cross_box_margin_x
                        and other["edge_error_px"][1] <= cross_box_margin_y
                        and abs(other["pixel"][0] - lx) <= max(8.0, w * 0.03)
                        and abs(other["pixel"][1] - ly) <= max(8.0, h * 0.08)
                        for other in all_projected
                    ):
                        info["reason"] = "green_overlap_cross_bulb_after_calibration"
                        if record:
                            self._visual_green_votes.pop(source_id, None)
                        return None, info
                    votes = self._advance_confirmation(
                        self._visual_green_votes,
                        source_id,
                        frame.timestamp,
                        {
                            "map_id": own["site"]["id"],
                            "head_id": chosen_head["head_id"],
                        },
                        0.3,
                        commit=record,
                    )
                    if (
                        votes["count"] < 3
                        or frame.timestamp - votes["first_time"] < 0.10
                    ):
                        info["reason"] = "green_same_red_track_confirming"
                        return None, info
                    info.update(
                        reason="green_same_verified_physical_red_track",
                        site=own["site"]["name"],
                        map_id=own["site"]["id"],
                        head_id=chosen_head["head_id"],
                    )
                    return self._match(own["site"], own["distance"],
                                       chosen_head), info
                # Sibling physical head. Its explicit map ownership proves it
                # belongs to the same logical signal, so it does not need to
                # have shown RED itself in this run. Require a live tracker,
                # multiple fresh frames, and no contemporaneous RED on another
                # head of the same signal.
                if any(
                    record_head_id(record) != chosen_head["head_id"]
                    and 0.0 <= frame.timestamp - record["time"]
                    <= PHYSICAL_RED_CONFLICT_ACTIVE_S
                    for _track_id, record in site_red
                ):
                    info["reason"] = "same_signal_conflicting_fresh_red"
                    return None, info
                votes_key = (chosen_site["id"], chosen_head["head_id"])
                votes = self._advance_confirmation(
                    self._mapped_head_green_votes,
                    votes_key,
                    frame.timestamp,
                    {
                        "map_id": chosen_site["id"],
                        "head_id": chosen_head["head_id"],
                    },
                    0.5,
                    commit=record,
                )
                if (
                    votes["count"] < 3
                    or frame.timestamp - votes["first_time"] < 0.10
                ):
                    info["reason"] = "green_sibling_head_confirming"
                    return None, info
                info.update(
                    reason="green_same_signal_sibling_head",
                    site=chosen_site["name"],
                    map_id=chosen_site["id"],
                    head_id=chosen_head["head_id"],
                )
                return self._match(chosen_site, chosen_lit["distance"],
                                   chosen_head), info
            # No cached red for this logical signal: ordinary green
            # association. The checks above already verified the physical
            # head, bbox coverage and cross-site uniqueness.
            info.update(
                reason="verified_lit_bulb",
                site=chosen_site["name"],
                map_id=chosen_site["id"],
                head_id=chosen_head["head_id"],
            )
            return self._match(chosen_site, chosen_lit["distance"],
                               chosen_head), info
        # Cross-approach projections may veto a map identity, but must
        # never become eligible matches for the current driving direction.
        projected = [item for item in all_projected if item["eligible"]]
        if not projected:
            info["reason"] = "no_forward_facing_site"
            return None, info
        mx, my = max(5.0, w * 0.018), max(6.0, h * 0.045)

        def cross_approach_ambiguous(chosen, margin_x, margin_y):
            x1, y1, x2, y2 = info["bbox"]
            center_x = (x1 + x2) / 2.0
            center_y = (y1 + y2) / 2.0

            def center_error(item):
                u, v = item["pixel"]
                return (u - center_x) ** 2 + (v - center_y) ** 2

            chosen_score = center_error(chosen)

            for other in all_projected:
                if other["eligible"]:
                    continue

                ox, oy = other["edge_error_px"]
                if ox > margin_x or oy > margin_y:
                    continue

                # A large detector box can contain both the ego lamp and
                # a perpendicular lamp. Even when the ego prediction is
                # closer to the box centre, overlap is NOT proof of identity.
                # Reject ambiguous GREEN rather than granting cross-traffic
                # permission. RED keeps its conservative stopping fallback.
                if condition.state.lower() == "green" and ox == 0.0 and oy == 0.0:
                    return True

                other_score = center_error(other)

                # Reject if a crossing-road lamp explains the
                # observed detection at least as well.
                if other_score <= chosen_score:
                    return True

            return False
        # Preserve the original, strict association for all colours.
        chosen = self._pick_unique(projected, mx, my)
        if chosen is not None and not cross_approach_ambiguous(chosen, mx, my):
            info.update(reason="strict", site=chosen["site"]["name"],
                        map_id=chosen["site"]["id"],
                        head_id=self._head_of(chosen)["head_id"],
                        predicted_px=tuple(round(z, 1) for z in chosen["pixel"]),
                        edge_error_px=tuple(round(z, 1) for z in chosen["edge_error_px"]))
            return self._match(chosen["site"], chosen["distance"],
                               self._head_of(chosen)), info

        nearest = sorted(
            projected, key=lambda q: sum((q["edge_error_px"][j] / (mx, my)[j]) ** 2
                                     for j in (0, 1))
        )
        if nearest:
            n = nearest[0]
            info.update(
                nearest_site=n["site"]["name"],
                nearest_map_id=n["site"]["id"],
                predicted_px=tuple(round(z, 1) for z in n["pixel"]),
                edge_error_px=tuple(round(z, 1) for z in n["edge_error_px"]),
            )

        # A horizontal bbox shift is visible in the recorded red-light run:
        # original RED was rejected despite <40 px edge error in 1280 px.
        # Red still requires the strict *vertical* projection, an approach
        # facing the route, an in-front stop line, and unique site geometry.
        if condition.state.lower() in ("red", "yellow", "amber", "orange"):
            # Yellow gets exactly the same bounded current-approach
            # association as red: otherwise a tiny bbox drift could make a
            # confirmed amber fail open while the car reaches the crossing.
            red_x = max(mx, w * RED_MARGIN_X_FRAC)
            selected_red = self._pick_unique(projected, red_x, my)
            if selected_red is None:
                info["reason"] = "red_projection_ambiguous_or_outside_gate"
                return None, info
            if cross_approach_ambiguous(selected_red, red_x, my):
                # An exact cross-facing bulb projection is positive evidence
                # for an OFF-route signal, not a plausible ego red. Reject it.
                # Otherwise a detector-box drift can still leave an ego red
                # plausible: keep only its stopping envelope, never its ID.
                x1, y1, x2, y2 = info["bbox"]
                box_cx, box_cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                close_cross = any(
                    not item["eligible"]
                    and abs(item["pixel"][0] - box_cx) <= max(1.0, w * 0.004)
                    and abs(item["pixel"][1] - box_cy) <= max(1.0, h * 0.006)
                    for item in all_projected
                )
                if close_cross:
                    info["reason"] = "red_projection_ambiguous_or_outside_gate"
                    return None, info
                info["reason"] = "ambiguous_current_approach_stop"
                info["fallback_distance_m"] = selected_red["distance"]
                info["candidate_map_id"] = selected_red["site"]["id"]
                return None, info
            info.update(
                reason="red_horizontal_projection_recovered",
                site=selected_red["site"]["name"],
                map_id=selected_red["site"]["id"],
                head_id=self._head_of(selected_red)["head_id"],
                predicted_px=tuple(round(z, 1) for z in selected_red["pixel"]),
                edge_error_px=tuple(round(z, 1) for z in selected_red["edge_error_px"]),
            )
            return self._match(selected_red["site"], selected_red["distance"],
                               self._head_of(selected_red)), info

        if condition.state.lower() != "green":
            info["reason"] = "strict_projection_rejected"
            return None, info
        # GREEN is only recovered against prior evidence for the same map
        # signal; a random crossing-road green cannot release a cached red.
        recently_red = {
            site_id for site_id, seen_at in self._red_sites.items()
            if 0.0 <= frame.timestamp - seen_at <= MAX_RED_ASSOCIATION_AGE_S
        }
        if not recently_red:
            info["reason"] = "no_previous_matched_red"
            return None, info
        recovery_x = max(mx, w * RECOVERY_MARGIN_X_FRAC)
        recovery_y = max(my, h * RECOVERY_MARGIN_Y_FRAC)
        # Reject ambiguity against ALL projected same-heading map sites,
        # not just those remembered as red. A different site's green must
        # never be misinterpreted as the previous red's green.
        chosen = self._pick_unique(projected, recovery_x, recovery_y)
        if (
            chosen is None
            or chosen["site"]["id"] not in recently_red
            or cross_approach_ambiguous(chosen, recovery_x, recovery_y)
        ):
            info["reason"] = "green_not_same_map_signal"
            return None, info
        info.update(reason="confirmed_green_reassociated",
                    site=chosen["site"]["name"],
                    map_id=chosen["site"]["id"],
                    head_id=self._head_of(chosen)["head_id"],
                    predicted_px=tuple(round(z, 1) for z in chosen["pixel"]),
                    edge_error_px=tuple(round(z, 1) for z in chosen["edge_error_px"]))
        return self._match(chosen["site"], chosen["distance"],
                           self._head_of(chosen)), info

    def _red_contradicted_by_better_green(
        self, state: VehicleState, frame: ImageFrame, red, all_lights
    ) -> bool:
        """Do not verify a far-off RED when another visible bulb fits ego GREEN.

        A fixed red-lit-pixel cutoff rejected real D2 red (73 px) as well
        as synthetic B3 tests, while D3's unrelated red missed by 65 px.
        Only RELATIVE, same-frame evidence may challenge the identity.
        Contradiction prevents a trusted RED identity; it does not itself
        grant clearance or change an existing red stop latch.
        """
        # This check runs BEFORE output filtering in apply(). Never let
        # outdated GREEN evidence revoke a fresh RED braking constraint.
        if not red.is_fresh or red.signal_lit_pixel is None:
            return False
        red_geometry, _ = self._candidate_geometry(state, frame, red)
        if red_geometry is None:
            return False
        width, height, red_sites = red_geometry
        red_lx, _ = red.signal_lit_pixel
        # A RED bbox belongs to one physical head. A GREEN on a sibling head
        # is not a contradiction of that RED, so restrict the comparison to
        # the RED's own matched head.
        red_match, _ = self.matching_site_detail(state, frame, red)
        if red_match is None:
            return False
        red_site_id = red_match[0]["id"]
        red_head_id = self._head_of(red_match[0])["head_id"]
        for other in all_lights:
            if (
                other is red
                or not other.is_fresh
                or other.state.lower() != "green"
                or not self._green_authorized(other)
                or other.signal_lit_pixel is None
                or (other.signal_track_id is not None
                    and other.signal_track_id == red.signal_track_id)
            ):
                continue
            geometry, _ = self._candidate_geometry(state, frame, other)
            if geometry is None:
                continue
            _, _, green_sites = geometry
            green_by_head = {
                (item["site"]["id"], self._head_of(item)["head_id"]): item
                for item in green_sites if item["eligible"]
            }
            gx, gy = other.signal_lit_pixel
            for red_site in red_sites:
                if not red_site["eligible"]:
                    continue
                if red_site["site"]["id"] != red_site_id:
                    continue
                if self._head_of(red_site)["head_id"] != red_head_id:
                    continue
                # A GREEN on a sibling head is not a contradiction of this
                # head's RED. Only the same physical lamp can disprove it.
                green_site = green_by_head.get(
                    (red_site["site"]["id"], self._head_of(red_site)["head_id"])
                )
                if green_site is None:
                    continue
                gu, gv = green_site["pixel"]
                green_dx = abs(gx - gu)
                green_dy = abs(gy - gv)
                red_dx = abs(red_lx - red_site["pixel"][0])
                # Require a sharply better, independently visible GREEN
                # bulb on the exact ego map site. A cross-approach green
                # that only aliases a YOLO box cannot supply this evidence.
                if (
                    green_dx <= max(6.0, width * 0.05)
                    and green_dy <= max(6.0, height * 0.075)
                    and red_dx >= max(width * 0.04,
                                      green_dx + width * 0.018)
                    and all(
                        (abs(item["pixel"][0] - gx) > width * 0.025
                         or abs(item["pixel"][1] - gy) > height * 0.055)
                        for item in green_sites if not item["eligible"]
                    )
                ):
                    return True
        return False

    def matching_site(self, state: VehicleState, frame: ImageFrame, condition):
        return self.matching_site_detail(state, frame, condition)[0]

    def diagnose(self, state: VehicleState, frame: ImageFrame, condition):
        """Read-only diagnostic view of one condition's association.

        This is the supported entry point for logging and offline analysis.
        It recomputes the decision against the committed control state but
        never advances a confirmation vote, never edits red history, and
        never changes the physical identity or release evidence. Use it
        instead of calling matching_site_detail from a diagnostic path.
        """
        return self.matching_site_detail(state, frame, condition, record=False)

    def control_state_snapshot(self) -> dict:
        """Return a JSON-safe, read-only copy of the matcher control state.

        Diagnostic callers can compare two snapshots to prove that a query did
        not advance green confirmation votes, red history or physical
        identity. The records are copies; mutating them cannot change the
        matcher.
        """

        def copied(record: dict) -> dict:
            return {
                name: (list(value) if isinstance(value, tuple) else value)
                for name, value in record.items()
            }

        return {
            "red_sites": {str(key): value for key, value in self._red_sites.items()},
            "visual_red_tracks": {
                str(key): copied(value)
                for key, value in self._visual_red_tracks.items()
            },
            "visual_green_votes": {
                str(key): copied(value)
                for key, value in self._visual_green_votes.items()
            },
            "mapped_head_green_votes": {
                f"{site_id}|{head_id}": copied(value)
                for (site_id, head_id), value
                in self._mapped_head_green_votes.items()
            },
            "paired_approach_heads": {
                str(key): copied(value)
                for key, value in self._paired_approach_heads.items()
            },
            "paired_green_votes": {
                str(key): copied(value)
                for key, value in self._paired_green_votes.items()
            },
            "competing_green_votes": {
                str(key): copied(value)
                for key, value in self._competing_green_votes.items()
            },
            "disputed_cross_red_tracks": {
                str(key): copied(value)
                for key, value in self._disputed_cross_red_tracks.items()
            },
        }

    def green_confirmation_state(self) -> dict:
        """Return a compact read-only view of every GREEN confirmation.

        Each record carries the first and last observation timestamp and the
        number of distinct observation frames, so a run trace can show which
        frame advanced which physical head. The records are copies.
        """
        snapshot = self.control_state_snapshot()
        return {
            "mapped_head": snapshot["mapped_head_green_votes"],
            "same_track": snapshot["visual_green_votes"],
            "paired": snapshot["paired_green_votes"],
            "paired_approach": snapshot["paired_approach_heads"],
            "competing": snapshot["competing_green_votes"],
        }

    def _diagnostic(self, now: float, info: dict, original_state: str,
                    output_state: str) -> None:
        if not self.debug or not math.isfinite(now):
            return
        # Sample the same failure instead of filling the Webots console.
        signature = (original_state, output_state, info.get("reason"),
                     info.get("nearest_map_id"), info.get("map_id"),
                     info.get("head_id"))
        if (signature == self._last_debug_signature
                and now - self._last_debug_at < DEBUG_INTERVAL_S):
            return
        self._last_debug_signature, self._last_debug_at = signature, now
        print(
            "[traffic-map]",
            f"input={original_state}",
            f"output={output_state}",
            f"reason={info.get('reason')}",
            f"site={info.get('site', info.get('nearest_site'))}",
            f"id={info.get('map_id', info.get('nearest_map_id'))}",
            f"head={info.get('head_id', info.get('nearest_head'))}",
            f"bbox={info.get('bbox')}",
            f"pred_px={info.get('predicted_px')}",
            f"edge_error_px={info.get('edge_error_px')}",
            f"lit_px={info.get('lit_pixel_px')}",
            f"lit_error_px={info.get('lit_error_px')}",
        )

    def apply(
        self, state: VehicleState, frame: ImageFrame, result: PerceptionResult
    ) -> PerceptionResult:
        if not result.traffic_conditions:
            return result
        # Cached per-site evidence is invalid if simulation time is rewound.
        # The observation clock makes that explicit: a frame older than the
        # last one observed is a new episode, not a continuation. Repeated
        # apply() calls for the same frame (equal timestamps) clear nothing.
        # Expiry only affects the green reassociation fallback, not the
        # planner's conservative red stop latch.
        rewound = (
            self._latest_frame_time is not None
            and frame.timestamp < self._latest_frame_time
        ) or any(frame.timestamp < seen for seen in self._red_sites.values())
        if rewound:
            self._red_sites.clear()
            self._visual_red_tracks.clear()
            self._visual_green_votes.clear()
            self._mapped_head_green_votes.clear()
            self._paired_approach_heads.clear()
            self._paired_green_votes.clear()
            self._competing_green_votes.clear()
            self._disputed_cross_red_tracks.clear()
        self._latest_frame_time = frame.timestamp
        self._red_sites = {
            key: seen for key, seen in self._red_sites.items()
            if 0 <= frame.timestamp - seen <= MAX_RED_ASSOCIATION_AGE_S
        }
        self._visual_red_tracks = {
            key: item for key, item in self._visual_red_tracks.items()
            if 0 <= frame.timestamp - item["time"]
            <= PHYSICAL_RED_TRACK_HISTORY_S
        }
        self._paired_approach_heads = {
            key: item for key, item in self._paired_approach_heads.items()
            if 0 <= frame.timestamp - item["last_time"] <= 20.0
        }
        self._paired_green_votes = {
            key: item for key, item in self._paired_green_votes.items()
            if key in self._paired_approach_heads
            and 0 <= frame.timestamp - item["last_time"] <= 0.4
        }
        self._visual_green_votes = {
            key: item for key, item in self._visual_green_votes.items()
            if key in self._visual_red_tracks
            and 0 <= frame.timestamp - item["last_time"] <= 0.3
        }
        self._mapped_head_green_votes = {
            key: item for key, item in self._mapped_head_green_votes.items()
            if 0 <= frame.timestamp - item["last_time"] <= 0.5
        }
        self._competing_green_votes = {
            key: item for key, item in self._competing_green_votes.items()
            if 0 <= frame.timestamp - item["last_time"] <= 0.65
        }
        self._disputed_cross_red_tracks = {
            key: item for key, item in self._disputed_cross_red_tracks.items()
            if 0 <= frame.timestamp - item["time"] <= 0.65
        }
        # A fresh, independently verified RED on the same logical signal is
        # a hard conflict with a GREEN on another head of that signal. Do not
        # let the GREEN release the latch in this frame. A RED that is itself
        # contradicted by a better same-head GREEN is not counted: that is the
        # established cross-red alias repair path, not a same-signal conflict.
        fresh_red_sites: set[int] = set()
        if result.is_fresh:
            for red in result.traffic_conditions:
                if (
                    not red.is_fresh
                    or red.condition_type not in ("traffic_light", "traffic_signal")
                    or red.state.lower() not in ("red", "yellow", "amber", "orange")
                ):
                    continue
                red_match, _ = self.matching_site_detail(state, frame, red)
                if red_match is None:
                    continue
                if self._red_contradicted_by_better_green(
                    state, frame, red, result.traffic_conditions
                ):
                    continue
                fresh_red_sites.add(red_match[0]["id"])
        # Build evidence BEFORE processing conditions so detection ordering
        # cannot change which colour acquires a map identity. A RED bbox
        # alone is not trusted when an independently tracked GREEN bulb
        # repeatedly fits the same ego-facing map lamp substantially better.
        competing_green = {}
        pending_competing_green = set()
        for green in (result.traffic_conditions if result.is_fresh else ()):
            if (
                not green.is_fresh
                or green.condition_type not in ("traffic_light", "traffic_signal")
                or green.state.lower() != "green"
                or not self._green_authorized(green)
                or green.signal_track_id is None
                or green.signal_lit_pixel is None
            ):
                continue
            candidates = []
            for red in result.traffic_conditions:
                if (
                    red is green
                    or not red.is_fresh
                    or red.state.lower() != "red"
                    or red.signal_track_id is None
                    or red.signal_track_id == green.signal_track_id
                    or red.signal_lit_pixel is None
                    or not self._red_contradicted_by_better_green(
                        state, frame, red, (green,)
                    )
                ):
                    continue
                red_match, _ = self.matching_site_detail(state, frame, red)
                if red_match is not None:
                    candidates.append((red_match[0]["id"], red.signal_track_id,
                                       red_match))
            if len(candidates) != 1:
                continue
            site_id, red_source_id, red_match = candidates[0]
            source_id = green.signal_track_id
            vote = self._advance_confirmation(
                self._competing_green_votes,
                source_id,
                frame.timestamp,
                {"site_id": site_id, "red_source_id": red_source_id},
                0.65,
            )
            pending_competing_green.add(source_id)
            if (
                vote["count"] >= 4
                and frame.timestamp - vote["first_time"] >= 0.25 - 1e-6
            ):
                competing_green[source_id] = red_match
                self._disputed_cross_red_tracks[red_source_id] = {
                    "site_id": site_id, "time": frame.timestamp
                }
        # Learn a *separate* head for the same inbound approach from two
        # independently tracked, simultaneously YELLOW lamps. Yellow is
        # exclusive to the active approach in this city's phase controller;
        # a red cross-traffic head cannot become a paired green source.
        # Do not infer a pair from two red heads (both approaches can be red).
        if result.is_fresh:
            yellows = [c for c in result.traffic_conditions
                       if c.is_fresh and c.condition_type in
                       ("traffic_light", "traffic_signal")
                       and c.state.lower() in ("yellow", "amber", "orange")
                       and c.signal_track_id is not None
                       and c.signal_lit_pixel is not None
                       and c.bounding_box is not None]
            for primary in yellows:
                primary_match, _ = self.matching_site_detail(state, frame, primary)
                if primary_match is None:
                    continue
                site, distance = primary_match
                if not 0 < distance <= 55.0:
                    continue
                px, py = primary.signal_lit_pixel
                for secondary in yellows:
                    if secondary is primary or (secondary.signal_track_id ==
                                                primary.signal_track_id):
                        continue
                    qx, qy = secondary.signal_lit_pixel
                    # Separately visible housings, comparable bulb height,
                    # and one near stop line; do not associate a distant
                    # crossing/junction lamp solely by matching colour.
                    if not (0.10 * frame.image.shape[1] <= abs(qx-px)
                            <= 0.48 * frame.image.shape[1]
                            and abs(qy-py) <= 0.065 * frame.image.shape[0]):
                        continue
                    if any((other is not primary and other is not secondary
                            and other.signal_track_id == secondary.signal_track_id)
                           for other in yellows):
                        continue
                    sid = secondary.signal_track_id
                    old = self._paired_approach_heads.get(sid)
                    if old is not None and old["map_id"] != site["id"]:
                        continue
                    self._paired_approach_heads[sid] = self._advance_confirmation(
                        self._paired_approach_heads,
                        sid,
                        frame.timestamp,
                        {"map_id": site["id"]},
                        20.0,
                    )
        updated = []
        for condition in result.traffic_conditions:
            if condition.condition_type not in ("traffic_light", "traffic_signal"):
                updated.append(condition)
                continue
            if (
                not result.is_fresh
                or not condition.is_fresh
                or condition.state.lower() not in LAMP_HEIGHTS_M
            ):
                updated.append(replace(condition, state="unknown",
                                       confidence=0.0, distance_m=None,
                                       signal_track_id=None,
                                       signal_head_id=None,
                                       signal_map_verified=False))
                continue
            match, diagnostic = self.matching_site_detail(state, frame, condition)
            # The representative mapped pole can leave the camera frame
            # while its same-phase second head stays visible. Require a
            # learned YELLOW pair, continuous physical tracker identity,
            # multiple fresh GREEN frames and no verified conflicting RED.
            # Never use the simulated phase schedule to authorize motion.
            if (match is None and condition.state.lower() == "green"
                    and self._green_authorized(condition)
                    and condition.signal_track_id in self._paired_approach_heads
                    and condition.signal_lit_pixel is not None):
                sid = condition.signal_track_id
                pair = self._paired_approach_heads[sid]
                own = next((site for site in self.sites
                            if site["id"] == pair["map_id"]), None)
                hx, hy = math.cos(state.heading_rad), math.sin(state.heading_rad)
                if own is not None:
                    sx, sy = own["stop"]
                    dist = ((sx - state.position[0]) * hx
                            + (sy - state.position[1]) * hy)
                    facing = (hx * own["heading"][0]
                              + hy * own["heading"][1])
                    conflicting = any(
                        other is not condition and other.is_fresh
                        and other.state.lower() == "red"
                        and self.matching_site(state, frame, other) is not None
                        and self.matching_site(state, frame, other)[0]["id"]
                        == own["id"]
                        for other in result.traffic_conditions
                    )
                    if (pair["count"] >= 2
                            and 0.0 < dist <= 45.0
                            and facing >= MIN_HEADING_DOT
                            and own["id"] in self._red_sites
                            and not conflicting):
                        votes = self._advance_confirmation(
                            self._paired_green_votes,
                            sid,
                            frame.timestamp,
                            {"map_id": own["id"]},
                            0.4,
                        )
                        if votes["count"] >= 3:
                            match = self._match(own, dist, None)
                            diagnostic["reason"] = "paired_approach_head_green"
            if (
                condition.state.lower() == "red"
                and condition.signal_track_id in self._disputed_cross_red_tracks
                and match is not None
                and self._disputed_cross_red_tracks[
                    condition.signal_track_id
                ]["site_id"] == match[0]["id"]
            ):
                diagnostic["reason"] = "independent_ego_green_disproved_red_identity"
                match = None
            if (
                condition.state.lower() == "green"
                and condition.signal_track_id in pending_competing_green
                and condition.signal_track_id not in competing_green
            ):
                # A single competing detection is not clearance, even when
                # its raw map position looks plausible. Require sustained
                # physical evidence before allowing planner-visible GREEN.
                diagnostic["reason"] = "competing_ego_green_confirming"
                match = None
            if (
                condition.state.lower() == "green"
                and condition.signal_track_id in competing_green
            ):
                match = competing_green[condition.signal_track_id]
                diagnostic["reason"] = "sustained_competing_lamps_ego_green"
            if (
                match is not None
                and condition.state.lower() == "red"
                and self._red_contradicted_by_better_green(
                    state, frame, condition, result.traffic_conditions
                )
            ):
                # Do not invent a trusted map identity for a visually
                # contradictory lamp. In particular, D3 cross-road RED
                # must not refresh the verified ego RED history.
                diagnostic["reason"] = "red_contradicted_by_ego_green_pixels"
                match = None
            if (
                match is not None
                and condition.state.lower() == "green"
                and match[0]["id"] in fresh_red_sites
            ):
                # Another head of this same signal shows a fresh, verified
                # RED in this frame. Report the conflict and keep the latch.
                diagnostic["reason"] = "same_signal_conflicting_fresh_red"
                match = None
            if match is None:
                if (
                    diagnostic.get("reason") == "ambiguous_current_approach_stop"
                    and condition.state.lower() in ("red", "yellow", "amber", "orange")
                    and diagnostic.get("fallback_distance_m") is not None
                ):
                    # Trust the STOP constraint, not the lamp's identity.
                    # Planner may latch the distance but a crossing GREEN
                    # cannot release it without a confirmed matching ID.
                    updated.append(replace(
                        condition,
                        distance_m=diagnostic["fallback_distance_m"],
                        signal_track_id=None,
                        signal_head_id=None,
                        signal_map_verified=False,
                        signal_candidate_id=diagnostic.get("candidate_map_id"),
                    ))
                    self._diagnostic(frame.timestamp, diagnostic,
                                     condition.state, condition.state)
                    continue
                # Never turn an off-route RED into a braking command. Also
                # never interpret a different approach's GREEN as permission
                # to release a cached signal.
                updated.append(replace(condition, state="unknown",
                                       confidence=0.0, distance_m=None,
                                       signal_track_id=None,
                                       signal_head_id=None,
                                       signal_map_verified=False))
                self._diagnostic(frame.timestamp, diagnostic, condition.state, "unknown")
            else:
                site, distance = match
                matched_head = site.get("head") or {}
                updated.append(replace(condition, distance_m=distance,
                                       signal_track_id=site["id"],
                                       signal_head_id=matched_head.get("head_id"),
                                       signal_map_verified=True,
                                       signal_stop_line_position_m=site["stop"]))
                if condition.state.lower() in ("red", "yellow", "amber", "orange"):
                    self._red_sites[site["id"]] = frame.timestamp
                if (
                    condition.state.lower() == "red"
                    and condition.signal_track_id is not None
                    and condition.signal_lit_pixel is not None
                ):
                    geometry, _ = self._candidate_geometry(state, frame, condition)
                    if geometry is not None:
                        width, height, candidates = geometry
                        matched_head = site.get("head")
                        current = next(
                            (item for item in candidates
                             if item["site"]["id"] == site["id"]
                             and matched_head is not None
                             and self._head_of(item)["head_id"]
                             == matched_head["head_id"]),
                            None,
                        )
                        if current is not None:
                            lx, ly = condition.signal_lit_pixel
                            px, py = current["pixel"]
                            offset_x, offset_y = lx - px, ly - py
                            # A reliably mapped RED can have a substantial
                            # *vertical* camera-pitch bias: B2 was 101 px
                            # off in a 720-pixel frame. This limit only
                            # controls whether a RED teaches its own physical
                            # track's pixel offset; it never authorizes GREEN
                            # without fresh same-track verification.
                            if (
                                abs(offset_x) <= width * 0.11
                                and abs(offset_y) <= height * 0.15
                            ):
                                source_id = condition.signal_track_id
                                x1, y1, x2, y2 = condition.bounding_box
                                box_size = (x2 - x1, y2 - y1)
                                head_id = self._head_of(current)["head_id"]
                                previous = self._visual_red_tracks.get(source_id)
                                if previous is not None and (
                                    previous["map_id"] == site["id"]
                                    and previous.get("head_id") == head_id
                                ):
                                    physical_group = previous.get(
                                        "physical_group", source_id
                                    )
                                else:
                                    # A change of tracker ID is not evidence
                                    # of a different physical lamp by itself.
                                    # Require close red-to-red residuals,
                                    # similar housing size and a short gap.
                                    compatible = [
                                        (other_id, item)
                                        for other_id, item
                                        in self._visual_red_tracks.items()
                                        if item["map_id"] == site["id"]
                                        and item.get("head_id") == head_id
                                        and 0.0 <= frame.timestamp - item["time"] <= 2.0
                                        and abs(offset_x - item["offset_px"][0])
                                        <= max(10.0, width * 0.018)
                                        and abs(offset_y - item["offset_px"][1])
                                        <= max(14.0, height * 0.05)
                                        and all(
                                            0.5 <= new_extent / old_extent <= 2.0
                                            for new_extent, old_extent in zip(
                                                box_size, item["box_size"]
                                            )
                                        )
                                    ]
                                    groups = {
                                        item.get("physical_group", other_id)
                                        for other_id, item in compatible
                                    }
                                    physical_group = (
                                        next(iter(groups))
                                        if len(groups) == 1 else source_id
                                    )
                                self._visual_red_tracks[source_id] = {
                                    "map_id": site["id"],
                                    "head_id": head_id,
                                    "time": frame.timestamp,
                                    "offset_px": (offset_x, offset_y),
                                    "box_size": box_size,
                                    "bbox": tuple(condition.bounding_box),
                                    "physical_group": physical_group,
                                }
                                self._visual_green_votes.pop(source_id, None)
                # A confirmed green for this exact map site may clear the
                # recovery evidence, but does not itself bypass the planner.
                self._diagnostic(frame.timestamp, diagnostic, condition.state,
                                 condition.state)
        return replace(result, traffic_conditions=tuple(updated))
