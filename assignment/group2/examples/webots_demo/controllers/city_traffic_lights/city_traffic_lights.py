"""Webots city intersection signal coordinator.

One Robot owns every LED; no per-intersection process overhead.
Traffic phases are mutually exclusive and include yellow + all-red buffers.
"""
import json
import os
from pathlib import Path

from controller import Robot

HERE = Path(__file__).resolve().parent
#: Test stimulus only: a run may point the coordinator at a frozen schedule file
#: (for example a long RED on the ego approach) without editing the production
#: configuration. Absent, the committed file is used unchanged.
CONFIG_ENV = "CITY_TRAFFIC_CONFIG"


def signal_phase(t, settings):
    ns_g=float(settings['north_south_green_s'])
    ew_g=float(settings['east_west_green_s'])
    amber=float(settings['yellow_s'])
    clearance=float(settings['all_red_s'])
    phases=(
        (ns_g, 'green','red'),
        (amber,'yellow','red'),
        (clearance,'red','red'),
        (ew_g,'red','green'),
        (amber,'red','yellow'),
        (clearance,'red','red'),
    )
    duration=sum(segment[0] for segment in phases)
    t=float(t)%duration
    for length,ns,ew in phases:
        if t < length:
            return ns,ew
        t-=length
    return 'red','red'


def canonical_led_name(name):
    """Return the configured LED name for a (possibly copied) Webots device.

    A copied signal Solid keeps the original LED names, and Webots may append a
    "(1)", "(2)" ... suffix to the *device* name.  Stripping that suffix maps every
    physical head of one logical signal back to the same configured LED, which is
    what lets one phase drive all of them.  The suffix is never interpreted as a
    second logical signal.
    """
    text = str(name)
    if text.endswith(")"):
        base, _, tail = text.rpartition("(")
        if tail[:-1].isdigit() and base:
            return base
    return text


def collect_signal_devices(robot, layout):
    """Find every LED by its native Webots tag, not the Python name cache.

    Robot.getDeviceByIndex() resolves duplicate names through a dictionary
    and silently returns the first matching LED. Native tags remain distinct.
    """
    from controller.wb import wb

    owners = {}
    for junction in layout['junctions']:
        for signal in junction['signals']:
            for color in ('red', 'yellow', 'green'):
                name = signal['name_prefix'] + '_' + color
                if name in owners:
                    raise ValueError('Duplicate configured LED name: ' + name)
                owners[name] = (junction['id'], signal['axis'], color)

    groups = {junction['id']: [] for junction in layout['junctions']}
    counts = {name: 0 for name in owners}
    for index in range(robot.getNumberOfDevices()):
        tag = wb.wb_robot_get_device_by_index(index)
        raw_name = wb.wb_device_get_name(tag)
        name = raw_name.decode('utf-8')
        canonical = canonical_led_name(name)
        if canonical not in owners:
            continue
        ident, axis, color = owners[canonical]
        groups[ident].append((axis, color, tag))
        counts[canonical] += 1
    missing = [name for name, count in counts.items() if count == 0]
    if missing:
        raise RuntimeError('Missing signal LEDs: ' + repr(missing))
    print('[traffic-lights] native LED instances:', sum(counts.values()),
          'configured:', len(owners),
          'copies:', sum(counts.values()) - len(owners), flush=True)
    return groups, wb


def load_config():
    """Return the schedule and the file it came from (env override for a run)."""
    override=os.environ.get(CONFIG_ENV)
    path=Path(override) if override else HERE/'traffic_light_config.json'
    return json.loads(path.read_text(encoding='utf8')), path


def main():
    cfg,cfg_path=load_config()
    print('[traffic-lights] schedule=', cfg_path, flush=True)
    layout=json.loads((HERE/'traffic_light_positions.json').read_text(encoding='utf8'))
    robot=Robot()
    step_ms=max(1,int(robot.getBasicTimeStep()))
    grouped, wb = collect_signal_devices(robot, layout)
    junction_groups = [(junction['id'], float(junction['offset_s']), grouped[junction['id']])
                       for junction in layout['junctions']]

    last_state={}
    while robot.step(step_ms) != -1:
        now=robot.getTime()
        for ident,offset,signals in junction_groups:
            ns,ew=signal_phase(now+offset+float(cfg.get('initial_phase_offset_s',0)),cfg)
            state=(ns,ew)
            if last_state.get(ident)==state:
                continue  # LED values only need updating when a light changes
            last_state[ident]=state
            for axis, color, tag in signals:
                active = ns if axis == 'NS' else ew
                wb.wb_led_set(tag, 1 if color == active else 0)

if __name__=='__main__':
    main()
