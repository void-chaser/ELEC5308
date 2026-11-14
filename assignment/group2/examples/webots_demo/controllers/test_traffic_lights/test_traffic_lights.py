"""Traffic-light test controller for Group 2 Webots.

One Robot owns every LED; no per-intersection process overhead.
Traffic phases are mutually exclusive and include yellow + all-red buffers.
"""
import json
from pathlib import Path

from controller import Robot

HERE = Path(__file__).resolve().parent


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


def main():
    cfg=json.loads((HERE/'traffic_light_config.json').read_text(encoding='utf8'))
    layout=json.loads((HERE/'traffic_light_positions.json').read_text(encoding='utf8'))
    robot=Robot()
    step_ms=max(1,int(robot.getBasicTimeStep()))
    junction_groups=[]
    for junction in layout['junctions']:
        signals=[]
        for signal in junction['signals']:
            pre=signal['name_prefix']
            devices={color:robot.getDevice(f'{pre}_{color}') for color in ('red','yellow','green')}
            signals.append((signal['axis'],devices))
        junction_groups.append((junction['id'],float(junction['offset_s']),signals))

    last_state={}
    while robot.step(step_ms) != -1:
        now=robot.getTime()
        for ident,offset,signals in junction_groups:
            ns,ew=signal_phase(now+offset+float(cfg.get('initial_phase_offset_s',0)),cfg)
            state=(ns,ew)
            if last_state.get(ident)==state:
                continue  # LED values only need updating when a light changes
            last_state[ident]=state
            for axis,dev in signals:
                active=ns if axis=='NS' else ew
                for color,led in dev.items():
                    led.set(1 if color==active else 0)

if __name__=='__main__':
    main()
