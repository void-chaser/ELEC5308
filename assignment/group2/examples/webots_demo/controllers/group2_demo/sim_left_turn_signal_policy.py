"""Config-driven Webots-only exemption for specified unsignalised LEFT turns.

Requires explicit opt-in and an allowlisted junction; ordinary signal
restrictions remain intact for straight/right and other intersections.
Not a traffic rule for real vehicles. Other obstacle/STOP constraints remain.
"""
from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

DEFAULT_POLICY = Path(__file__).with_name("sim_turn_signal_policy.json")


class SimLeftTurnSignalPolicy:
    MAX_SITE_DISTANCE_M = 55.0
    MAX_MANEUVER_DISTANCE_M = 85.0
    MAX_ALIGNMENT_ERROR_M = 30.0

    def __init__(self, *, enabled=False, config_path=DEFAULT_POLICY):
        self.enabled = bool(enabled)
        self._config_path = Path(config_path)
        self.allowed_junctions = frozenset()
        self._last_site = None
        if self.enabled:
            try:
                data = json.loads(self._config_path.read_text(encoding="utf-8"))
                entries = data["left_turn_signal_exempt_junctions"]
                if not isinstance(entries, list) or not all(
                    isinstance(x, str) and x.startswith("G_") for x in entries
                ):
                    raise ValueError("invalid junction allowlist")
                self.allowed_junctions = frozenset(entries)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                print("[sim-left-turn] disabled invalid configuration:", exc, flush=True)
                self.enabled = False

    def _route_matches(self, instruction, phase):
        if instruction is None or phase is None:
            return False
        if getattr(instruction, "status", None) not in (
            "NAVIGATING", "ARRIVAL_APPROACH"
        ):
            return False
        distance = phase.get("distance_m")
        if (
            not isinstance(distance, (int, float))
            or not math.isfinite(float(distance))
            or not 0.0 < float(distance) <= self.MAX_SITE_DISTANCE_M
        ):
            return False

        # Use the FIRST junction manoeuvre, not a distant LEFT beyond a
        # nearer RIGHT/STRAIGHT. Lane-change edges are not junction turns.
        turns = sorted(
            (
                edge for edge in getattr(instruction, "local_edges", ())
                if getattr(edge, "edge_type", None) in ("left", "right", "straight")
                and isinstance(getattr(edge, "distance_to_m", None),
                               (int, float))
                and math.isfinite(float(edge.distance_to_m))
                and float(edge.distance_to_m) >= 0.0
            ),
            key=lambda edge: float(edge.distance_to_m),
        )
        if turns:
            edge = turns[0]
            if edge.edge_type != "left":
                return False
            maneuver_dist = float(edge.distance_to_m)
            junction = getattr(edge, "junction_id", None)
            if junction is not None and str(junction) != (
                "G_" + phase["site"].split("_")[1]
            ):
                return False
        else:
            if getattr(instruction, "next_maneuver", None) != "left":
                return False
            maneuver_dist = getattr(
                instruction, "distance_to_maneuver_m", None
            )
            if not isinstance(maneuver_dist, (int, float)):
                return False
            maneuver_dist = float(maneuver_dist)
        return (
            math.isfinite(maneuver_dist)
            and 0.0 <= maneuver_dist <= self.MAX_MANEUVER_DISTANCE_M
            and abs(maneuver_dist - float(distance))
            <= self.MAX_ALIGNMENT_ERROR_M
        )

    def apply(self, state, result, instruction, planner, matcher):
        if not self.enabled:
            return result
        phase = matcher.expected_approach_phase(state)
        if phase is None:
            self._last_site = None
            return result
        junction = "G_" + phase["site"].split("_")[1]
        if (
            junction not in self.allowed_junctions
            or not self._route_matches(instruction, phase)
        ):
            self._last_site = None
            return result
        site = next(
            (entry for entry in matcher.sites if entry["name"] == phase["site"]),
            None,
        )
        if site is None:
            return result
        site_id = site["id"]

        # Only discard a cached stop for THIS map approach. An identityless
        # restriction or another junction's stop remains fail-closed.
        if (
            planner._red_light_world_position is not None
            and site_id in (
                planner._red_light_signal_track_id,
                planner._red_light_candidate_id,
            )
        ):
            planner._clear_red_light_tracking()

        filtered = []
        for cond in result.traffic_conditions:
            if (
                cond.condition_type in ("traffic_light", "traffic_signal")
                and cond.state.lower() in ("red", "yellow", "amber", "orange")
                and site_id in (
                    cond.signal_track_id, cond.signal_candidate_id,
                )
            ):
                filtered.append(replace(
                    cond, state="unknown", confidence=0.0, distance_m=None,
                    signal_map_verified=False, signal_track_id=None,
                    signal_candidate_id=None,
                ))
            else:
                filtered.append(cond)
        if self._last_site != site_id:
            self._last_site = site_id
            print(
                "[sim-left-turn-exempt]",
                f"junction={junction} signal={phase['site']}",
                "mode=webots_config_only",
                flush=True,
            )
        return replace(result, traffic_conditions=tuple(filtered))
