"""Webots-only red/yellow observation countdown and site-phase release.

Start the timer when the correct map signal's RED or YELLOW is first
verified, even while the ego is still approaching. At the deadline,
release only if the ego is stopped with a same-site red latch and the
real simulation controller phase has turned green. This never allows a
timer to override an actual red light. Disabled by default.
"""
from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

_CONFIG = (
    Path(__file__).resolve().parent.parent
    / "city_traffic_lights" / "traffic_light_config.json"
)


class SimTimedGreenFallback:
    """Arm on a verified signal; permit release at its next safe green."""

    STOPPED_SPEED_MPS = 0.20
    STATIONARY_DWELL_S = 0.65
    MIN_GREEN_ELAPSED_S = 0.0
    MIN_GREEN_REMAINING_S = 0.50
    MAX_STOP_GAP_M = 8.0
    MAX_ANCHOR_ERROR_M = 3.0
    RED_COUNTDOWN_S = 5.0
    YELLOW_COUNTDOWN_S = 7.0

    def __init__(self, *, enabled: bool = False, config_path: Path = _CONFIG):
        self.enabled = enabled
        self._config_path = Path(config_path)
        self._stop_site_id = None
        self._stopped_since = None
        self._released_site_id = None
        self._last_log_s = float("-inf")
        self._site_schedule = None
        self._cycle_s = None
        self._initial_offset_s = None
        self._observed_site_id = None
        self._observed_since_s = None
        self._observed_colour = None
        self._required_countdown_s = None
        self._last_sim_time_s = None

    def _reset_stop(self) -> None:
        self._stop_site_id = None
        self._stopped_since = None

    def _reset_observation(self) -> None:
        self._observed_site_id = None
        self._observed_since_s = None
        self._observed_colour = None
        self._required_countdown_s = None
        self._reset_stop()

    def _arm_from_verified_colour(self, mapped_result, site_id, colour, now):
        """Arm once from a VERIFIED current-approach RED/YELLOW observation.

        Never restart the countdown when a detector ID changes, or when
        the lamp later disappears from the camera. Cross-approach objects
        have no authority to start this site-specific timer.
        """
        if self._observed_since_s is not None:
            return
        for condition in mapped_result.traffic_conditions:
            if (
                condition.condition_type not in ("traffic_light", "traffic_signal")
                or not condition.is_fresh
                or not condition.signal_map_verified
                or condition.signal_track_id != site_id
            ):
                continue
            seen = condition.state.lower()
            if seen == "red" and colour == "red":
                countdown = self.RED_COUNTDOWN_S
            elif seen in ("yellow", "amber", "orange") and colour == "yellow":
                countdown = self.YELLOW_COUNTDOWN_S
            else:
                continue
            self._observed_since_s = now
            self._observed_site_id = site_id
            self._observed_colour = seen
            self._required_countdown_s = countdown
            print(
                "[sim-timed-light-arm]",
                f"site_id={site_id} colour={seen} sim_s={now:.3f}",
                f"countdown_s={countdown:.1f}",
                flush=True,
            )
            break

    def _phase_window(self, matcher, site, timestamp):
        """Controller-exact phase, cached separately for every physical lamp.

        Load the immutable controller cycle once, including each junction's
        independent phase offset; only the simulation clock advances per step.
        """
        if self._site_schedule is None:
            try:
                cfg = json.loads(self._config_path.read_text(encoding="utf-8"))
                ns = float(cfg["north_south_green_s"])
                ew = float(cfg["east_west_green_s"])
                yellow = float(cfg["yellow_s"])
                all_red = float(cfg["all_red_s"])
                initial = float(cfg.get("initial_phase_offset_s", 0))
                values = (ns, ew, yellow, all_red, initial)
                if not all(math.isfinite(value) for value in values):
                    return None
                if not (ns > 0 and ew > 0 and yellow >= 0 and all_red >= 0):
                    return None
                cycle = ns + ew + 2.0 * (yellow + all_red)
                windows = {}
                for item in matcher.sites:
                    offset = float(matcher._phase_offsets[item["name"]])
                    if not math.isfinite(offset):
                        return None
                    start = (
                        0.0 if item["arm"] in ("N", "S")
                        else ns + yellow + all_red
                    )
                    duration = ns if item["arm"] in ("N", "S") else ew
                    windows[item["id"]] = (offset, start, start + duration)
                self._site_schedule = windows
                self._cycle_s = cycle
                self._initial_offset_s = initial
            except (OSError, KeyError, ValueError, TypeError, OverflowError):
                return None
        window = self._site_schedule.get(site["id"])
        if window is None:
            return None
        offset, start, end = window
        clock = (float(timestamp) + self._initial_offset_s + offset) % self._cycle_s
        green = start <= clock < end
        remaining = end - clock if green else 0.0
        until_green = 0.0 if green else (start - clock) % self._cycle_s
        return green, clock - start, remaining, until_green

    @staticmethod
    def _visible_target(state, frame, raw_result, matcher, site_id):
        """Actual coloured bulb in the camera ROI, not a cross-road detection."""
        for cond in raw_result.traffic_conditions:
            if (
                cond.condition_type not in ("traffic_light", "traffic_signal")
                or cond.state.lower() not in ("red", "yellow", "green")
                or cond.bounding_box is None
            ):
                continue
            geometry, _ = matcher._candidate_geometry(state, frame, cond)
            if geometry is None:
                continue
            w, h, projected = geometry
            candidate = next(
                (item for item in projected
                 if item["site"]["id"] == site_id and item["eligible"]),
                None,
            )
            if candidate is None:
                continue
            ex, ey = candidate["edge_error_px"]
            if ex > max(6.0, w * 0.035) or ey > max(6.0, h * 0.065):
                continue
            if cond.signal_lit_pixel is not None:
                lx, ly = cond.signal_lit_pixel
                u, v = candidate["pixel"]
                if (
                    abs(lx - u) > max(10.0, w * 0.055)
                    or abs(ly - v) > max(12.0, h * 0.09)
                ):
                    continue
            return True
        return False

    @staticmethod
    def _hide_false_red(mapped_result, site_id):
        """Drop only a visually ungrounded RED alias for this GREEN-phase site."""
        amended = []
        for condition in mapped_result.traffic_conditions:
            if (
                condition.condition_type in ("traffic_light", "traffic_signal")
                and condition.state.lower() in ("red", "yellow", "amber", "orange")
                and (condition.signal_track_id == site_id
                     or condition.signal_candidate_id == site_id)
            ):
                amended.append(replace(
                    condition,
                    state="unknown", confidence=0.0, distance_m=None,
                    signal_track_id=None, signal_candidate_id=None,
                    signal_map_verified=False,
                ))
            else:
                amended.append(condition)
        return replace(mapped_result, traffic_conditions=tuple(amended))

    def apply(self, state, frame, raw_result, mapped_result, planner, matcher):
        if not self.enabled:
            return mapped_result
        now = float(state.timestamp)
        if (
            self._last_sim_time_s is not None
            and now < self._last_sim_time_s
        ):
            # A world restart rewinds sim time; the previous run's
            # countdown must never authorize this run's intersection.
            self._reset_observation()
            self._released_site_id = None
        self._last_sim_time_s = now
        if (
            not math.isfinite(now)
            or abs(float(frame.timestamp) - now) > 0.20
            or not raw_result.is_fresh
            or not mapped_result.is_fresh
        ):
            self._reset_stop()
            return mapped_result

        phase = matcher.expected_approach_phase(state)
        if phase is None:
            self._reset_observation()
            self._released_site_id = None
            return mapped_result
        site = next((s for s in matcher.sites if s["name"] == phase["site"]), None)
        if site is None:
            self._reset_stop()
            return mapped_result
        schedule = self._phase_window(matcher, site, now)
        if schedule is None:
            self._reset_stop()
            return mapped_result
        green, elapsed, remaining_green, until_green = schedule
        site_id = site["id"]
        if self._observed_site_id not in (None, site_id):
            self._reset_observation()
            self._released_site_id = None
        if green != (phase["expected_colour"] == "green"):
            self._reset_stop()
            return mapped_result
        # Start counting on the first verified RED or YELLOW observation
        # while APPROACHING, before the vehicle has stopped or latched.
        self._arm_from_verified_colour(
            mapped_result, site_id, phase["expected_colour"], now
        )
        # D4 can latch a verified RED in the Planner on the previous
        # planning cycle, before this adapter sees the cached latch. If
        # the original detector track is then lost, arm from that existing
        # same-site latch rather than waiting forever for another verified
        # pixel. Keep a full red 5 s countdown from the first evidence.
        if (
            self._observed_site_id is None
            and planner._red_light_world_position is not None
            and site_id in (
                planner._red_light_signal_track_id,
                planner._red_light_candidate_id,
            )
            and phase["expected_colour"] == "red"
        ):
            # Adapters and lightweight test planners may have a valid
            # red latch but no observation timestamp. Missing history must
            # fail closed rather than aborting the entire controller.
            original_seen = getattr(planner, "_red_light_last_seen_s", None)
            if (
                original_seen is not None
                and math.isfinite(float(original_seen))
                and 0.0 <= now - float(original_seen) <= 3.0
            ):
                self._observed_site_id = site_id
                self._observed_since_s = float(original_seen)
                self._observed_colour = "red_latch"
                self._required_countdown_s = self.RED_COUNTDOWN_S
                print(
                    "[sim-timed-light-arm]",
                    f"site_id={site_id} source=planner_red_latch",
                    f"sim_s={original_seen:.3f} countdown_s=5.0",
                    flush=True,
                )
        # A camera detection is not proof that the exact stop-line lamp is
        # still visible. At D4, the visible crossing RED was close enough
        # to the ego projection to continually reset the old fallback.
        # Once stopped with a SAME-SITE red latch, the *simulation controller*
        # is authoritative for this opt-in recovery regardless of raw boxes.
        #
        # Prevent wrongly map-aliased cross RED from immediately re-latching
        # after release, but only while the same scheduled GREEN continues.
        if self._released_site_id == site_id:
            if green:
                return self._hide_false_red(mapped_result, site_id)
            self._released_site_id = None

        if self._observed_site_id != site_id:
            if (
                planner._red_light_world_position is not None
                and now - self._last_log_s >= 1.0
            ):
                self._last_log_s = now
                print(
                    "[sim-timed-light-blocked]",
                    f"site={site['name']} reason=no_verified_red_or_yellow_arm",
                    f"latched_id={planner._red_light_signal_track_id}",
                    f"candidate={planner._red_light_candidate_id}",
                    flush=True,
                )
            return mapped_result

        anchor = planner._red_light_world_position
        heading = planner._red_light_heading
        if (
            anchor is None
            or heading is None
            or site_id not in (
                planner._red_light_signal_track_id,
                planner._red_light_candidate_id,
            )
        ):
            self._reset_stop()
            return mapped_result
        forward_gap = phase["distance_m"] - float(planner.front_overhang_m)
        anchor_gap = (
            (anchor[0] - state.position[0]) * math.cos(heading)
            + (anchor[1] - state.position[1]) * math.sin(heading)
        )
        if (
            not 0.0 <= forward_gap <= self.MAX_STOP_GAP_M
            or not 0.0 <= anchor_gap <= self.MAX_STOP_GAP_M
            or abs(anchor_gap - forward_gap) > self.MAX_ANCHOR_ERROR_M
            or state.speed_mps > self.STOPPED_SPEED_MPS
        ):
            self._reset_stop()
            return mapped_result

        if self._stop_site_id != site_id or self._stopped_since is None:
            self._stop_site_id = site_id
            self._stopped_since = now
        countdown_elapsed = now - self._observed_since_s
        remaining_countdown = max(
            0.0, self._required_countdown_s - countdown_elapsed
        )
        if now - self._last_log_s >= 1.0:
            self._last_log_s = now
            print(
                "[sim-timed-light]",
                f"site={site['name']} stopped=1 mode=observed_countdown",
                f"first_seen={self._observed_colour}",
                f"countdown_remaining_s={remaining_countdown:.2f}",
                f"phase={'green' if green else 'red_or_yellow'}",
                f"until_green_s={until_green:.2f}",
                f"green_remaining_s={remaining_green:.2f}",
                "source=webots_controller_schedule_only",
                flush=True,
            )
        if (
            countdown_elapsed < self._required_countdown_s
            or now - self._stopped_since < self.STATIONARY_DWELL_S
            or not green
            or elapsed < self.MIN_GREEN_ELAPSED_S
            or remaining_green < self.MIN_GREEN_REMAINING_S
        ):
            return mapped_result

        # The simulation controller's exact schedule is permitted here
        # ONLY after a stopped, existing same-site red latch, never while
        # driving toward an intersection. It is NOT a perception substitute.
        if not planner.release_red_light_stop(same_signal_confirmed=True):
            return mapped_result
        self._released_site_id = site_id
        self._reset_observation()
        print(
            "[sim-timed-light-release]",
            f"site={site['name']} sim_s={now:.3f}",
            f"green_remaining_s={remaining_green:.2f}",
            "source=webots_controller_schedule_only",
            flush=True,
        )
        return self._hide_false_red(mapped_result, site_id)
