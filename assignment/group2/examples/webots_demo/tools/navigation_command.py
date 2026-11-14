#!/usr/bin/env python3
"""Send a destination/stop request to opt-in group2_demo waypoint navigation.

Examples, from project root:
  python examples/webots_demo/tools/navigation_command.py --list
  python examples/webots_demo/tools/navigation_command.py EXIT_G_V_C_4_5
  python examples/webots_demo/tools/navigation_command.py PARK_G_V_B_1_2_R_01
  python examples/webots_demo/tools/navigation_command.py --stop
"""
from __future__ import annotations

import argparse
import json
import uuid
from pathlib import Path

BASE=Path(__file__).resolve().parents[1] / 'waypoints'

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('destination',nargs='?',help='destination ID from grid_destinations.json')
    p.add_argument('--stop',action='store_true',help='brake and clear the current route')
    p.add_argument('--list',action='store_true',help='list destinations and availability')
    args=p.parse_args()
    catalog=json.loads((BASE/'grid_destinations.json').read_text(encoding='utf-8'))
    if args.list:
        print('PERIMETER EXITS:')
        for item in catalog['exits']:
            print(f'  {item["id"]:30s} {item["status"]}')
        print('PARKING SPACES (available only):')
        avail=[p for p in catalog['parking_spaces'] if p['status']=='available']
        for item in avail:
            print(f'  {item["id"]:35s} available')
        print(f'{len(avail)} statically checked spaces. Reachability is determined when planning.')
        return
    if not args.stop and not args.destination:
        p.error('select a destination or use --stop')
    if not args.stop:
        all_targets={d['id']:d for d in catalog['exits']+catalog['parking_spaces']}
        if args.destination not in all_targets:
            p.error('destination ID not in catalog; use --list')
        if all_targets[args.destination]['status']!='available':
            p.error('selected destination is occupied or unavailable')
    message=submit_navigation_request(None if args.stop else args.destination,
                                      action='stop' if args.stop else 'navigate')
    print('Sent',message['action'],message['destination_id'] or '', 'to',BASE/'navigation_request.json')
    print('Check waypoints/navigation_status.json for IDLE/RUNNING/ARRIVED or errors.')


def submit_navigation_request(destination_id, action='navigate'):
    """Send a command used by both the terminal and the interactive map."""
    if action not in ('navigate', 'stop'):
        raise ValueError('action must be navigate or stop')
    message={'request_id':uuid.uuid4().hex,'action':action,
             'destination_id':destination_id if action=='navigate' else None}
    target=BASE/'navigation_request.json'; tmp=BASE/'.navigation_request.tmp'
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp.write_text(json.dumps(message,indent=2),encoding='utf-8')
    tmp.replace(target)
    return message

if __name__=='__main__':main()
