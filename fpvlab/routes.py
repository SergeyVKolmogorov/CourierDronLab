"""Reproducible expanding-ring tour, not a collision-free real flight planner."""
import json, math
from pathlib import Path

def catalogue():
    return json.loads((Path(__file__).resolve().parents[1]/'configs/omsk_post_offices.json').read_text(encoding='utf8'))

def enu(lat,lon,ref):
    return ((lon-ref[1])*111320*math.cos(math.radians(ref[0])),(lat-ref[0])*111320)

def spiral_route(ref,alt=60):
    offices=catalogue()['offices']; pts=[]
    for o in offices:
        x,y=enu(o['lat'],o['lon'],ref)
        pts.append(dict(x=x,y=y,z=alt,delivery=False,name=o['name'],lat=o['lat'],lon=o['lon'],address=o['address']))
    nearest=min(pts,key=lambda q:math.hypot(q['x'],q['y'])); pts.remove(nearest)
    angle=math.atan2(nearest['x'],nearest['y'])
    # Clockwise concentric 2 km rings, starting with the globally nearest office.
    pts.sort(key=lambda q:(int(math.hypot(q['x'],q['y'])//2000),(math.atan2(q['x'],q['y'])-angle)%(2*math.pi),math.hypot(q['x'],q['y'])))
    return [nearest]+pts
