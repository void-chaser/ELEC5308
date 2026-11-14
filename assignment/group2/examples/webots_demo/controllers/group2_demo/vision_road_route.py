"""Experimental junction-connection route policy for ordinary vision road tests.

This policy never takes an active lane change. It searches only the directed
graph after every `change_left`/`change_right` edge has been removed, and it
returns an explicit unreachable error instead of falling back to a graph that
contains change edges. Each junction connector is accepted only when its
identity, entry lane, exit lane, maneuver and junction agree with the map and
with the representative scope rules below.

The module plans geometry only. It does not drive Webots, select speeds, or
reference traffic lights, obstacles or lane-change observers.
"""
from __future__ import annotations

import itertools
import math
import sys
from collections.abc import Iterable
from pathlib import Path
from typing import Any

_TOOLS = Path(__file__).resolve().parents[2] / 'tools'
if str(_TOOLS) not in sys.path:
    sys.path.insert(0, str(_TOOLS))
if __package__:
    from .navigation_route_planner import (
        ARRIVAL_TOLERANCE_M,
        START_SNAP_MAX_M,
        check_maneuvers,
    )
else:
    from navigation_route_planner import (
        ARRIVAL_TOLERANCE_M,
        START_SNAP_MAX_M,
        check_maneuvers,
    )
from plan_waypoint_route import astar, nearest_waypoint
from route_cost_model import RouteCostModel

POLICY_ID = 'vision_road_no_lane_change_v1'
#: Junction exit selection used by both road and parking routes.  It mirrors the
#: base generator's lane rules: no road lane change; a right turn must enter from
#: the rightmost lane and may choose any target lane (the generator's selectable
#: target-lane rule); a left turn must enter and leave on the leftmost lanes; a
#: straight movement must use the generator's relative-lane mapping.  The
#: connector geometry, curvature, steering and swept body are still checked when
#: the plan is built.
JUNCTION_EXIT_POLICY_ID = 'junction_exit_select_v1'
#: Version 2 is the generated, turn-ready exit-selection release.  It is only
#: active on a graph that carries the generated configuration; the base graph
#: keeps the accepted v1 behaviour.
EXIT_SELECTION_RULE_VERSION = 'junction_exit_select_v2'
EXIT_SELECTION_POLICY_ID = 'vision_road_no_lane_change_v2'
#: Junction exit selection is a permission rule, not a cost heuristic.  The
#: router takes the shortest legal route; a target that needs a selectable far
#: exit is not penalised for using it.  The connector geometry is verified when
#: the plan is built.
CHANGE_TYPES = frozenset({'change_left', 'change_right'})
CONNECTOR_TYPES = frozenset({'straight', 'left', 'right'})
#: Heading change below this is a straight connector. Same rule as
#: generate_webots_waypoints.generate(): abs(angle) < radians(35).
STRAIGHT_HEADING_LIMIT_DEG = 35.0


class VisionRoutePolicyError(ValueError):
    """Raised when the experimental policy rejects a route or connector."""


def lane_count(graph: dict[str, Any], lane: dict[str, Any]) -> int:
    """Number of lanes travelling in the lane's direction on its road."""
    road = graph['roads'][lane['road_id']]
    if lane['direction'] == 'F':
        return int(road['number_of_forward_lanes'])
    return int(road['number_of_lanes']) - int(road['number_of_forward_lanes'])


def connector_id_of(edge: dict[str, Any]) -> str | None:
    """Return `{junction}:C{n}` for a junction connector edge.

    A connector edge joins an entry lane node to the first connector node, or
    a connector node to an exit lane node, or two connector nodes. The
    connector identity is therefore read from whichever endpoint is a
    connector node, and must agree with the edge's junction_id.
    """
    junction = edge.get('junction_id')
    for node in (edge.get('from'), edge.get('to')):
        if not isinstance(node, str):
            continue
        parts = node.split(':')
        if len(parts) >= 3 and len(parts[1]) >= 2 and parts[1][0] in 'CX' \
                and parts[1][1:].isdigit():
            if junction is not None and parts[0] != junction:
                return None
            return ':'.join(parts[:2])
    return None


def change_free_graph(graph: dict[str, Any]) -> tuple[dict[str, Any], int]:
    """Return a copy of `graph` without change edges, and the number removed."""
    edges = [edge for edge in graph['edges'] if edge.get('type') not in CHANGE_TYPES]
    return {**graph, 'edges': edges}, len(graph['edges']) - len(edges)


def forbidden_edges_in(route_edges: Iterable[dict[str, Any]]) -> list[tuple[Any, Any, Any]]:
    """Return (from, to, type) for every change edge in a returned route."""
    return [(e.get('from'), e.get('to'), e.get('type'))
            for e in route_edges if e.get('type') in CHANGE_TYPES]


def _normalised_position(index: int, count: int) -> float:
    """Lateral position in [0, 1]: 0 = rightmost, 1 = leftmost."""
    return 0.0 if count <= 1 else index / (count - 1)


def straight_exit_index(src_index: int, src_count: int, dst_count: int) -> int | None:
    """Exit lane index that the same relative lateral position maps to.

    Returns None when no single exit lane is nearest to the entry position
    (an exact tie between two exits), so the caller must reject the connector
    instead of guessing.
    """
    target = _normalised_position(src_index, src_count) * (dst_count - 1)
    distances = [(abs(index - target), index) for index in range(dst_count)]
    distances.sort()
    if len(distances) > 1 and abs(distances[0][0] - distances[1][0]) < 1e-9:
        return None
    return distances[0][1]


def maneuver_from_heading(entry_heading_rad: float, exit_heading_rad: float) -> str:
    """Maneuver implied by the real heading change, using the generator's 35 degree rule."""
    delta = math.atan2(math.sin(exit_heading_rad - entry_heading_rad),
                       math.cos(exit_heading_rad - entry_heading_rad))
    if abs(delta) < math.radians(STRAIGHT_HEADING_LIMIT_DEG):
        return 'straight'
    return 'right' if delta < 0 else 'left'


def _allowlist_entry(allowlist: Iterable[dict[str, Any]], junction: str, src_road: str,
                     src_lane: int, maneuver: str, dst_road: str, dst_lane: int):
    for entry in allowlist:
        if (entry['junction'] == junction and entry['from_road'] == src_road
                and entry['from_lane'] == src_lane and entry['maneuver'] == maneuver
                and entry['to_road'] == dst_road and entry['to_lane'] == dst_lane):
            return entry
    return None


def connector_applicability(graph: dict[str, Any], edge: dict[str, Any],
                            allowlist: Iterable[dict[str, Any]] = ()) -> dict[str, Any]:
    """Decide whether one junction connector may be used by the route policy.

    A connector is usable only when one of these holds:

    * it was produced by the base generator (no `experimental_rule` tag), which
      already applied its own maneuver filters; or
    * it exactly matches an entry of the explicit allow-list.

    In both cases the identity must hold: both lanes exist, the entry lane ends at
    the named junction, the exit lane starts there, the road is not a u-turn, and the
    connector carries an identity. The maneuver label must agree with the real heading
    change between the entry and exit lanes, so a forged label is rejected.
    """
    kind = edge.get('type')
    record: dict[str, Any] = {
        'connector_id': connector_id_of(edge),
        'junction_id': edge.get('junction_id'),
        'from_lane_id': edge.get('from_lane_id'),
        'to_lane_id': edge.get('to_lane_id'),
        'maneuver': kind,
        'policy_id': POLICY_ID,
        'accepted': False,
        'reason': None,
        'basis': None,
    }

    def reject(reason: str) -> dict[str, Any]:
        record['reason'] = reason
        return record

    if kind not in CONNECTOR_TYPES:
        return reject('not_a_junction_connector')
    lanes = graph.get('lanes', {})
    src_lane = lanes.get(edge.get('from_lane_id'))
    dst_lane = lanes.get(edge.get('to_lane_id'))
    if src_lane is None or dst_lane is None:
        return reject('lane_identity_missing')
    junction = edge.get('junction_id')
    if not junction or junction not in graph.get('junctions', {}):
        return reject('junction_unknown')
    if src_lane.get('to_junction') != junction or dst_lane.get('from_junction') != junction:
        return reject('lane_not_attached_to_junction')
    if src_lane['road_id'] == dst_lane['road_id']:
        return reject('u_turn_or_same_road')
    if record['connector_id'] is None:
        return reject('connector_identity_missing')

    entry_node = graph['waypoints'].get(src_lane['waypoint_ids'][-1]) if src_lane.get('waypoint_ids') else None
    exit_node = graph['waypoints'].get(dst_lane['waypoint_ids'][0]) if dst_lane.get('waypoint_ids') else None
    if entry_node is None or exit_node is None:
        return reject('lane_geometry_missing')
    implied = maneuver_from_heading(entry_node['heading_rad'], exit_node['heading_rad'])
    if implied != kind:
        return reject(f'label_mismatch:geometry_implies_{implied}')

    if edge.get('rule_version') == EXIT_SELECTION_RULE_VERSION:
        registry = (graph.get('junction_connections') or {}).get('connectors') or {}
        released = registry.get(record['connector_id'])
        if released is None:
            return reject('exit_selection_not_released')
        if released.get('status') != 'route_enabled':
            return reject('exit_selection_not_route_enabled')
        if (released.get('junction_id') != junction
                or released.get('entry_lane_id') != edge.get('from_lane_id')
                or released.get('exit_lane_id') != edge.get('to_lane_id')
                or released.get('maneuver') != kind):
            return reject('exit_selection_identity_mismatch')
        record['accepted'] = True
        record['reason'] = 'accepted'
        record['basis'] = 'generated_exit_selection_v2'
        record['conditions'] = released.get('conditions')
        return record

    if edge.get('experimental_rule') is None:
        record['accepted'] = True
        record['reason'] = 'accepted'
        record['basis'] = 'base_generator'
        return record
    entry = _allowlist_entry(allowlist, junction, src_lane['road_id'], int(src_lane['lane_index']),
                             kind, dst_lane['road_id'], int(dst_lane['lane_index']))
    if entry is None:
        return reject('experimental_connector_not_on_allowlist')
    record['accepted'] = True
    record['reason'] = 'accepted'
    record['basis'] = 'explicit_allowlist:' + str(entry.get('rationale', ''))
    return record


def generator_exit_index(src_index: int, src_count: int, dst_count: int) -> int:
    """The base generator's exit lane for a straight movement.

    This is the exact formula in generate_webots_waypoints.generate().  It is
    deliberately not the stricter normalised-position formula: a lane-count
    change can legitimately land on a different relative index, and the generated
    connector is the authority for that junction.
    """
    expected = (src_index + 0.5) * dst_count / max(1, src_count) - 0.5
    return max(0, min(dst_count - 1, round(expected)))


def junction_exit_connector(graph: dict[str, Any], edge: dict[str, Any]) -> bool:
    """Unified junction exit rule, shared by road and parking destinations.

    Ordinary-road lane changes are removed before the search.  At a junction the
    entry lane is constrained by the maneuver and the exit lane is selected by
    the generator's authored rule:

    * right: rightmost entry lane; any target-direction exit lane (selectable
      target lane, not an any-entry/any-exit free-for-all);
    * left: leftmost entry and leftmost exit;
    * straight: the generator's relative-lane exit.

    This is not a lane-change permission: the entry restriction and the later
    identity/heading/endpoint/steering/swept-body checks all still apply.  The
    previous parking-only lane-continuous rule was stricter than the map's
    generator and rejected legal selectable exits; it is retained below for its
    regression tests, but parking no longer uses it.
    """
    kind = edge.get('type')
    if kind not in CONNECTOR_TYPES:
        return True
    if edge.get('rule_version') == EXIT_SELECTION_RULE_VERSION:
        identity = connector_id_of(edge)
        registry = (graph.get('junction_connections') or {}).get('connectors') or {}
        record = registry.get(identity)
        return bool(record and record.get('status') == 'route_enabled')
    src = graph.get('lanes', {}).get(edge.get('from_lane_id'))
    dst = graph.get('lanes', {}).get(edge.get('to_lane_id'))
    if src is None or dst is None:
        return False
    src_index = int(src['lane_index'])
    dst_index = int(dst['lane_index'])
    src_count = lane_count(graph, src)
    dst_count = lane_count(graph, dst)
    if kind == 'right':
        return src_index == 0
    if kind == 'left':
        return src_index == src_count - 1 and dst_index == dst_count - 1
    if kind == 'straight':
        return dst_index == generator_exit_index(src_index, src_count, dst_count)
    return True


def lane_continuous_connector(graph: dict[str, Any], edge: dict[str, Any]) -> bool:
    """Whether a connector is a lane-discipline exit choice, not a hidden lane change.

    A right turn must leave the right-hand lane and enter the right-hand lane of
    the new road; a left turn must leave the left-hand lane and enter the
    left-hand lane; a straight connector must map the same relative lateral
    position.  The base generator also emits "candidate movements" from any lane
    to any exit lane, which a search can abuse exactly like a lane change.  The
    parking approach uses this stricter rule; ordinary road destinations keep
    the accepted connector policy so their verified history is not rewritten.
    """
    kind = edge.get('type')
    if kind not in CONNECTOR_TYPES:
        return True
    src = graph.get('lanes', {}).get(edge.get('from_lane_id'))
    dst = graph.get('lanes', {}).get(edge.get('to_lane_id'))
    if src is None or dst is None:
        return False
    src_index = int(src['lane_index'])
    dst_index = int(dst['lane_index'])
    src_count = lane_count(graph, src)
    dst_count = lane_count(graph, dst)
    if kind == 'straight':
        expected = straight_exit_index(src_index, src_count, dst_count)
        return expected is not None and dst_index == expected
    if kind == 'right':
        return src_index == 0 and dst_index == 0
    if kind == 'left':
        return src_index == src_count - 1 and dst_index == dst_count - 1
    return True


def usable_edges(graph: dict[str, Any], allowlist: Iterable[dict[str, Any]] = (),
                 connector_filter: Any = None) -> list[dict[str, Any]]:
    """Return the edges the search may use: no change edges, no rejected connectors.

    Connectors are removed before A*, so a search cannot find a forbidden shortest path,
    have it rejected afterwards, and miss a valid alternative.  `connector_filter` is an
    optional stricter predicate applied on top of the accepted connector policy.
    """
    allowlist = list(allowlist)
    kept = []
    for edge in graph['edges']:
        kind = edge.get('type')
        if kind in CHANGE_TYPES:
            continue
        if kind in CONNECTOR_TYPES:
            if not connector_applicability(graph, edge, allowlist)['accepted']:
                continue
            if connector_filter is not None and not connector_filter(graph, edge):
                continue
        kept.append(edge)
    return kept


# ---------------------------------------------------------------------------
# Soft straight-lane preference
# ---------------------------------------------------------------------------
#: Identity of the lane-preference rule.  It is reported on every route so a
#: planned route states which rule produced its lane assignment.
LANE_PREFERENCE_RULE_VERSION = 'lane_preference_v1'
#: A same-corridor candidate may be at most this much slower than the search
#: optimum.  The corridor, the junction sequence, the entry manoeuvres and the
#: final lane are identical by construction, so the only difference is the
#: lateral geometry at one junction.  The largest increase measured over the
#: eleven B4 destinations is 0.43 s (D11); this value is a guard, not a weight,
#: and it is never added to the reported estimated travel time.
LANE_PREFERENCE_ETA_TOLERANCE_S = 1.0
#: Bounded candidate enumeration: a pathological route must not explode here.
LANE_PREFERENCE_MAX_CANDIDATES = 32


def preferred_through_lane_indices(count: int) -> tuple[int, ...]:
    """Through-lane indices a straight-driving route prefers, out of count lanes.

    The map numbers lanes from the right of the direction of travel: index 0 is
    the lane next to the centreline on this left-hand-traffic map, and index
    count-1 is the leftmost lane, on the kerb side.  This is the rule the issue
    states in full only for four and two lanes: four lanes prefer the two central
    lanes, and two lanes prefer the left through lane.  Three lanes (and five or
    more) keep the same "as central as the map allows" reading, which is the
    middle lane for an odd count and the two middle lanes for an even count.
    """
    if count <= 1:
        return (0,)
    if count == 2:
        return (1,)
    if count % 2:
        return (count // 2,)
    return (count // 2 - 1, count // 2)


def _normalised_lateral(index: int, count: int) -> float:
    """Lateral position in [0, 1]: 0 is the rightmost lane, 1 is the leftmost.

    Normalising by the lane count keeps the lateral direction meaningful when the
    number of lanes changes along the corridor: index 2 of three lanes and index
    2 of four lanes are not the same physical position, so comparing raw indices
    would invent or hide a lateral move.
    """
    return 0.0 if count <= 1 else index / (count - 1)


def lane_position(graph: dict[str, Any], lane_id: Any) -> dict[str, Any] | None:
    """Lane index, count and normalised lateral position of one lane."""
    lane = graph.get('lanes', {}).get(lane_id)
    if lane is None:
        return None
    count = lane_count(graph, lane)
    index = int(lane['lane_index'])
    return {'lane_id': lane_id, 'lane_index': index, 'lane_count': count,
            'normalised_lateral': round(_normalised_lateral(index, count), 6)}


def lane_preference_records(graph: dict[str, Any],
                            chain: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Judge the through lanes one connector chain selects.

    A lane is judged only where the route then continues straight through the
    junction that follows it.  That is the only place the preference may act:

    * the last lane of a route is never judged, because the declared goal or the
      destination's parking bay fixes it;
    * a lane whose next movement is a turn is already fixed by the accepted
      maneuver rule (a right turn enters from the kerb lane, a left turn from
      the leftmost lane), so it is not a free choice;
    * the start lane is never judged, because ordinary road lane changes are
      outside this round and the start pose is not a routing decision.
    """
    records: list[dict[str, Any]] = []
    for position, segment in enumerate(chain):
        if position + 1 >= len(chain):
            break
        if chain[position + 1].get('maneuver') != 'straight':
            continue
        lane = graph.get('lanes', {}).get(segment.get('to_lane_id'))
        if lane is None:
            continue
        count = lane_count(graph, lane)
        wanted = preferred_through_lane_indices(count)
        index = int(lane['lane_index'])
        records.append({
            'position': position,
            'junction_id': segment.get('junction_id'),
            'connector_id': segment.get('connector_id'),
            'lane_id': segment.get('to_lane_id'),
            'road_id': lane['road_id'],
            'lane_index': index,
            'lane_count': count,
            'preferred_indices': list(wanted),
            'preferred': index in wanted,
            'normalised_lateral': round(_normalised_lateral(index, count), 6),
        })
    return records


def lane_preference_score(records: list[dict[str, Any]]) -> dict[str, int]:
    """Score the through lanes a route chooses, not the shape it drives.

    Only the judged lanes contribute: those are the lanes the preference may
    actually select.  preferred counts the judged lanes that sit in a preferred
    index, and index_changes counts consecutive judged lanes with a different
    index.  The lateral-shape check is separate and is computed over the whole
    straight run by straight_run_lane_sequences; keeping it out of this score is
    what stops a route from buying a middle lane with an out-and-back move.
    """
    preferred = sum(1 for record in records if record['preferred'])
    index_changes = sum(
        1 for before, after in itertools.pairwise(records)
        if after['lane_index'] != before['lane_index'])
    return {'preferred': preferred, 'index_changes': index_changes}


def _run_reversals(positions: list[dict[str, Any]]) -> int:
    """Direction changes of a lateral profile; a shift out and back counts one."""
    direction = 0
    reversals = 0
    for before, after in itertools.pairwise(positions):
        delta = after['normalised_lateral'] - before['normalised_lateral']
        if abs(delta) <= 1e-9:
            continue
        sign = 1 if delta > 0 else -1
        if direction and sign != direction:
            reversals += 1
        direction = sign
    return reversals


def straight_run_lane_sequences(graph: dict[str, Any],
                                chain: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Lane sequence of every straight run, entry and end lanes included.

    A run starts on the lane where the vehicle begins to go straight - the start
    lane, or the exit lane of the turn that precedes the run - and ends on the
    lane where it stops going straight: the lane it turns from, or the declared
    goal lane.  A turn closes the current run and its exit lane opens the next
    one, so a lateral comparison never spans two different road directions.

    The end lane belongs to the run even when a turn or the destination fixes
    it.  That is the point of this sequence: a route that walks out to a middle
    lane and back inside one run has moved laterally twice, however fixed its
    two ends are, and the judged-lane score alone cannot see it.
    """
    if not chain:
        return []
    entry_lane_id = chain[0].get('from_lane_id')
    lane_ids = [entry_lane_id] if entry_lane_id else []
    lane_ids.extend(segment.get('to_lane_id') for segment in chain)
    runs: list[list[Any]] = []
    current: list[Any] = [lane_ids[0]]
    for segment, lane_id in zip(chain, lane_ids[1:]):
        if segment.get('maneuver') == 'straight':
            current.append(lane_id)
        else:
            runs.append(current)
            current = [lane_id]
    runs.append(current)

    records: list[dict[str, Any]] = []
    for run_lane_ids in runs:
        positions = [lane_position(graph, lane_id) for lane_id in run_lane_ids]
        complete = all(position is not None for position in positions)
        known = [position for position in positions if position is not None]
        records.append({
            'lane_ids': list(run_lane_ids),
            'lane_indices': [position['lane_index'] for position in known],
            'lane_counts': [position['lane_count'] for position in known],
            'normalised_lateral': [position['normalised_lateral'] for position in known],
            'complete': complete,
            'reversals': _run_reversals(known) if complete else None,
        })
    return records


def _known_reversals(values: Iterable[Any]) -> int:
    return sum(value for value in values if isinstance(value, int))


def adds_a_lateral_reversal(baseline: Iterable[Any], candidate: Iterable[Any]) -> bool:
    """Whether the candidate adds a left-right reversal to a straight run.

    The two routes share the corridor, the junction sequence and the maneuvers,
    so their runs line up.  A candidate is refused when it increases the
    reversal count of any corresponding run, even if another run gets calmer: a
    route that zig-zags somewhere is not a better lane assignment.
    """
    baseline = list(baseline)
    candidate = list(candidate)
    if len(baseline) != len(candidate):
        return _known_reversals(candidate) > _known_reversals(baseline)
    return any(
        before is not None and after is not None and after > before
        for before, after in zip(baseline, candidate))


def lane_preference_rank(score: dict[str, int], reversals: int, seconds: float) -> tuple:
    """Order two lane assignments on one corridor.

    More preferred through lanes first, then lane continuity (when both central
    lanes are suitable the route keeps the one it is already in), then fewer
    lateral reversals, then the shorter physical travel time.
    """
    return (score['preferred'], -score['index_changes'],
            -int(reversals), -float(seconds))


def connector_chain_of_edges(edges: Iterable[dict[str, Any]]) -> list[dict[str, Any]]:
    """One record per connector run on a route, in traversal order."""
    chain: list[dict[str, Any]] = []
    for edge in edges:
        kind = edge.get('type')
        if kind not in CONNECTOR_TYPES:
            continue
        identity = connector_id_of(edge)
        if chain and identity is not None and chain[-1]['connector_id'] == identity:
            continue
        chain.append({
            'junction_id': edge.get('junction_id'),
            'connector_id': identity,
            'maneuver': kind,
            'from_lane_id': edge.get('from_lane_id'),
            'to_lane_id': edge.get('to_lane_id'),
        })
    return chain


def _connector_choices(edges: Iterable[dict[str, Any]]) -> dict[tuple, list[tuple]]:
    """Index the legal connector edges the route search may still use."""
    choices: dict[tuple, list[tuple]] = {}
    for edge in edges:
        kind = edge.get('type')
        if kind not in CONNECTOR_TYPES:
            continue
        identity = connector_id_of(edge)
        if identity is None:
            continue
        key = (edge.get('junction_id'), edge.get('from_lane_id'), kind)
        bucket = choices.setdefault(key, [])
        if any(identity == item[0] for item in bucket):
            continue
        bucket.append((identity, edge.get('to_lane_id')))
    return choices


def _same_corridor_chains(chain: list[dict[str, Any]], start_lane: Any, final_lane: Any,
                          choices: dict[tuple, list[tuple]],
                          limit: int) -> list[tuple]:
    """Connector chains that keep the corridor, the junctions and the maneuvers.

    The only degree of freedom is which legal connector each junction takes.  A
    chain that leaves the start lane, skips a junction, changes a maneuver or
    lands anywhere but the declared final lane is not a candidate.
    """
    found: list[tuple] = []

    def walk(position: int, lane: Any, chosen: list[tuple]) -> None:
        if len(found) > limit:
            return
        if position == len(chain):
            if lane == final_lane:
                found.append(tuple(chosen))
            return
        segment = chain[position]
        for identity, exit_lane in choices.get(
                (segment['junction_id'], lane, segment['maneuver']), ()):
            chosen.append((identity, exit_lane))
            walk(position + 1, exit_lane, chosen)
            chosen.pop()

    walk(0, start_lane, [])
    return found


def apply_lane_preference(graph: dict[str, Any], ids: list[str],
                          edges: list[dict[str, Any]], seconds: float, *,
                          cost_model: RouteCostModel, start_id: str,
                          goal_id: str) -> tuple[list[str], list[dict[str, Any]],
                                                 float, dict[str, Any]]:
    """Prefer a central through lane among the legal routes of one corridor.

    The leg the search returned is the reference.  Candidates must keep its
    directed-road corridor, its junction sequence, its maneuvers and its final
    lane, so a candidate can never add a junction, a detour or a road lane
    change: the only connector edges left to the candidate search are the ones
    the same legal edge set already allows.  A candidate is adopted only when it
    selects strictly more preferred through lanes, adds no lateral reversal to
    any straight run of the route and stays inside
    LANE_PREFERENCE_ETA_TOLERANCE_S.  Otherwise the reference route is returned
    unchanged.  The lane score and the lateral-shape check are separate on
    purpose: the score may only rank lanes the preference can select, while the
    shape check must see the whole straight run, including the entry and end
    lanes that a turn or the destination fixes.

    The returned seconds is always the physical travel time of the returned
    route under the shared cost model; the preference itself never enters it.
    """
    chain = connector_chain_of_edges(edges)
    baseline_records = lane_preference_records(graph, chain)
    baseline_score = lane_preference_score(baseline_records)
    baseline_runs = straight_run_lane_sequences(graph, chain)
    baseline_reversals = [run['reversals'] for run in baseline_runs]
    record: dict[str, Any] = {
        'rule_version': LANE_PREFERENCE_RULE_VERSION,
        'enabled': True,
        'applied': False,
        'eta_tolerance_s': LANE_PREFERENCE_ETA_TOLERANCE_S,
        'baseline': {
            'connector_ids': [item['connector_id'] for item in chain],
            'estimated_travel_time_s': round(float(seconds), 2),
            'score': baseline_score,
            'lanes': baseline_records,
            # The lateral-shape check is reported beside the score, not inside
            # it: the score only ranks the lanes the preference may select.
            'lateral_reversals': _known_reversals(baseline_reversals),
            'straight_runs': baseline_runs,
        },
        'chosen': None,
        'candidates': [],
        'blocked_choices': [],
        'reason': 'baseline_kept',
    }
    if not chain:
        record['reason'] = 'no_junction_on_the_route'
        return ids, edges, seconds, record
    if not baseline_records:
        record['reason'] = 'no_consecutive_straight_lane_to_prefer'
        return ids, edges, seconds, record
    if all(item['preferred'] for item in baseline_records):
        record['reason'] = 'baseline_already_uses_preferred_through_lanes'
        return ids, edges, seconds, record

    start_lane = graph['waypoints'][start_id].get('lane_id')
    final_lane = chain[-1].get('to_lane_id')
    if start_lane is None or final_lane is None:
        record['reason'] = 'lane_identity_unavailable'
        return ids, edges, seconds, record
    choices = _connector_choices(graph['edges'])
    chains = _same_corridor_chains(chain, start_lane, final_lane, choices,
                                   LANE_PREFERENCE_MAX_CANDIDATES)
    if len(chains) > LANE_PREFERENCE_MAX_CANDIDATES:
        record['reason'] = 'too_many_same_corridor_candidates'
        return ids, edges, seconds, record
    baseline_chain = tuple((item['connector_id'], item['to_lane_id']) for item in chain)
    # Which connector of each junction is still admitted once the declared final
    # lane, the junction sequence and the maneuvers are kept.  Recording the ones
    # that are not makes a refused middle lane explainable instead of invisible.
    admitted = [set() for _ in chain]
    for candidate_chain in chains:
        for position, (identity, _exit_lane) in enumerate(candidate_chain):
            admitted[position].add(identity)
    blocked: list[dict[str, Any]] = []
    for lane_record in baseline_records:
        if lane_record['preferred']:
            continue
        position = lane_record['position']
        segment = chain[position]
        alternatives = [
            {'connector_id': identity, 'exit_lane_id': exit_lane,
             'keeps_the_declared_route': identity in admitted[position]}
            for identity, exit_lane in choices.get(
                (segment['junction_id'], segment['from_lane_id'],
                 segment['maneuver']), ())
            if identity != segment['connector_id']
        ]
        if alternatives:
            blocked.append({
                'position': position,
                'junction_id': segment['junction_id'],
                'lane_id': lane_record['lane_id'],
                'lane_index': lane_record['lane_index'],
                'lane_count': lane_record['lane_count'],
                'preferred_indices': lane_record['preferred_indices'],
                'alternatives': alternatives,
            })
    record['blocked_choices'] = blocked

    best = None
    best_key = None
    for candidate in chains:
        if candidate == baseline_chain:
            continue
        identity = {connector_id for connector_id, _ in candidate}
        restricted = [edge for edge in graph['edges']
                      if edge.get('type') not in CONNECTOR_TYPES
                      or connector_id_of(edge) in identity]
        entry: dict[str, Any] = {
            'connector_ids': [connector_id for connector_id, _ in candidate],
            'exit_lane_ids': [exit_lane for _, exit_lane in candidate],
            'accepted': False,
        }
        try:
            candidate_ids, candidate_edges, candidate_seconds = astar(
                {**graph, 'edges': restricted}, start_id, goal_id,
                cost_model=cost_model)
        except (ValueError, KeyError):
            entry['reason'] = 'not_reachable_with_only_these_connectors'
            record['candidates'].append(entry)
            continue
        candidate_chain = connector_chain_of_edges(candidate_edges)
        if ([(item['connector_id'], item['to_lane_id']) for item in candidate_chain]
                != list(candidate)):
            entry['reason'] = 'search_did_not_reproduce_the_candidate_chain'
            record['candidates'].append(entry)
            continue
        candidate_records = lane_preference_records(graph, candidate_chain)
        candidate_score = lane_preference_score(candidate_records)
        candidate_runs = straight_run_lane_sequences(graph, candidate_chain)
        candidate_reversals = [run['reversals'] for run in candidate_runs]
        delta = float(candidate_seconds) - float(seconds)
        entry.update({
            'estimated_travel_time_s': round(float(candidate_seconds), 2),
            'eta_delta_s': round(delta, 2),
            'score': candidate_score,
            'lanes': candidate_records,
            'lateral_reversals': _known_reversals(candidate_reversals),
            'straight_runs': candidate_runs,
        })
        if candidate_score['preferred'] <= baseline_score['preferred']:
            entry['reason'] = 'not_more_preferred_through_lanes'
        elif adds_a_lateral_reversal(baseline_reversals, candidate_reversals):
            entry['reason'] = 'adds_a_lateral_zig_zag'
        elif delta > LANE_PREFERENCE_ETA_TOLERANCE_S + 1e-9:
            entry['reason'] = 'slower_than_the_tolerance'
        else:
            entry['accepted'] = True
            entry['reason'] = 'prefers_more_through_lanes'
            key = lane_preference_rank(candidate_score,
                                       _known_reversals(candidate_reversals),
                                       candidate_seconds)
            if best_key is None or key > best_key:
                best_key = key
                best = (candidate_ids, candidate_edges, float(candidate_seconds),
                        candidate_score, entry)
        record['candidates'].append(entry)

    if best is None:
        record['reason'] = 'no_same_corridor_candidate_improves_the_through_lane'
        return ids, edges, seconds, record
    best_ids, best_edges, best_seconds, best_score, entry = best
    record['applied'] = True
    record['reason'] = 'prefers_more_through_lanes'
    record['chosen'] = {
        'connector_ids': entry['connector_ids'],
        'score': best_score,
        'lateral_reversals': entry['lateral_reversals'],
        'estimated_travel_time_s': round(best_seconds, 2),
        'eta_delta_s': round(best_seconds - float(seconds), 2),
    }
    return best_ids, best_edges, best_seconds, record


def create_vision_road_route(graph: dict[str, Any], start_pose: tuple[float, float, float],
                             goal_waypoint_id: str,
                             allowlist: Iterable[dict[str, Any]] = (),
                             connector_filter: Any = None,
                             banned_connectors: Iterable[str] = (),
                             cost_model: RouteCostModel | None = None,
                             lane_preference: bool = False) -> dict[str, Any]:
    """Plan an ordinary-road route with no lane change and only usable connectors.

    Order of operations, which matters for correctness:

    1. Reject an unsupported goal explicitly (goal must be a waypoint of the graph).
    2. Snap the start within START_SNAP_MAX_M, never onto a neighbouring lane.
    3. Remove change edges and every connector that is not usable, BEFORE the search.
       A search therefore cannot pick a forbidden shortest path and miss a valid
       alternative.
    4. Search. If no route exists, raise VisionRoutePolicyError. Never fall back to a
       graph that contains change edges.
    5. Apply the soft straight-lane preference (opt-in for the normal demo entry): it may
       only re-select the legal connectors of the same corridor, and it keeps the
       reference route whenever no same-corridor candidate is better.
    6. Check the returned path again: any change edge, or any connector that does not
       pass, is an error. Nothing inconsistent flows to the consumer.

    The default keeps the historic behaviour: callers that do not ask for the
    preference get exactly the route they got before it existed.
    """
    allowlist = list(allowlist)
    banned = set(banned_connectors)
    if not isinstance(goal_waypoint_id, str) or goal_waypoint_id not in graph['waypoints']:
        raise VisionRoutePolicyError('goal waypoint is absent from the graph')
    model = cost_model if cost_model is not None else RouteCostModel.from_graph(graph)
    x, y, yaw = start_pose
    start = nearest_waypoint(graph, float(x), float(y), math.degrees(float(yaw)),
                             max_snap=START_SNAP_MAX_M)
    removed_change = sum(1 for e in graph['edges'] if e.get('type') in CHANGE_TYPES)

    def acceptable(candidate_graph: dict[str, Any], edge: dict[str, Any]) -> bool:
        """Executable geometry first, then the caller's lane rule.

        A connector whose real curvature, endpoints or swept body fails cannot
        be driven, so it is removed before the search instead of being found as
        the shortest route and rejected afterwards.
        """
        if not model.connector_executable(edge):
            return False
        if connector_id_of(edge) in banned:
            return False
        return True if connector_filter is None else bool(
            connector_filter(candidate_graph, edge))

    free = {**graph, 'edges': usable_edges(graph, allowlist, acceptable)}
    try:
        ids, edges, seconds = astar(free, start, goal_waypoint_id, cost_model=model)
    except ValueError as error:
        raise VisionRoutePolicyError(
            f'unreachable without lane change: {start} -> {goal_waypoint_id}'
        ) from error
    if lane_preference:
        ids, edges, seconds, preference = apply_lane_preference(
            free, ids, edges, seconds,
            cost_model=model, start_id=start, goal_id=goal_waypoint_id)
    else:
        preference = {
            'rule_version': LANE_PREFERENCE_RULE_VERSION,
            'enabled': False,
            'applied': False,
            'reason': 'lane_preference_not_requested_by_the_caller',
        }
    forbidden = forbidden_edges_in(edges)
    if forbidden:
        raise VisionRoutePolicyError(f'forbidden change edges in route: {forbidden[:3]}')
    # One record per connector instance on the route (a connector is a chain of
    # edges), in traversal order, with the number of edges it covers.
    records: list[dict[str, Any]] = []
    for edge in edges:
        if edge.get('type') not in CONNECTOR_TYPES:
            continue
        record = connector_applicability(graph, edge, allowlist)
        if records and records[-1]['connector_id'] == record['connector_id'] \
                and record['connector_id'] is not None:
            records[-1]['edges_covered'] += 1
            continue
        record['edges_covered'] = 1
        records.append(record)
    rejected = [record for record in records if not record['accepted']]
    if rejected:
        raise VisionRoutePolicyError(
            'route uses an unaccepted connector: ' + str(rejected[0]['reason'])
        )
    verified = check_maneuvers(graph, edges)
    active_policy = (EXIT_SELECTION_POLICY_ID
                     if graph.get('junction_connections') else POLICY_ID)
    return {
        'policy_id': active_policy,
        'cost_model_id': model.model_id,
        'cost_model': model.as_record(),
        'start_id': start,
        'goal_id': goal_waypoint_id,
        'banned_connectors': sorted(banned),
        'estimated_travel_time_s': round(seconds, 2),
        'route_uses_lane_change_edge': False,
        'lane_change_edges_removed_before_search': removed_change,
        'connectors': records,
        'turn_entry_lanes_checked': len(verified),
        'waypoints': [graph['waypoints'][wid] for wid in ids],
        'edges': edges,
        'lane_preference': preference,
        'arrival_tolerance_m': ARRIVAL_TOLERANCE_M,
        'warning': 'Experimental no-lane-change route; not a complete city navigation product.',
    }
