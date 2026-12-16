#!/usr/bin/env python3
"""Controlled diagnostic for seeding a newly spawned IMU's position history."""
import argparse
import json
import math
from pathlib import Path
import queue
import subprocess
import carla

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--port', type=int, required=True)
p.add_argument('--helper', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--moving', action='store_true', help='accelerate the vehicle before sampling')
a = p.parse_args()
if a.output.exists(): raise FileExistsError(a.output)
client = carla.Client('127.0.0.1', a.port); client.set_timeout(90)
world = client.get_world(); settings = world.get_settings()
if not (settings.synchronous_mode and settings.fixed_delta_seconds is not None and abs(settings.fixed_delta_seconds - .05) < 1e-8):
    raise ValueError('requires a dedicated synchronous 20 Hz world')
actors=[]; report={'training_ready':False, 'scope':'controlled sensor location-history initialization', 'error':None}
def get_frame(q, frame):
    while True:
        item = q.get(timeout=10)
        if item.frame >= frame:
            if item.frame != frame: raise RuntimeError('sensor frame mismatch')
            return item
def values(x): return [x.accelerometer.x,x.accelerometer.y,x.accelerometer.z,x.gyroscope.x,x.gyroscope.y,x.gyroscope.z,x.compass]
def seed(sensor, old, latest):
    args = [str(a.helper), str(a.port), str(sensor.id)]
    args += [str(v) for point in (old, latest) for v in (point.x, point.y, point.z)]
    args += ['0.05']
    return subprocess.run(args, capture_output=True, text=True, timeout=40)
try:
    vehicle = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.lincoln.mkz_2020'), world.get_map().get_spawn_points()[0])
    if vehicle is None: raise RuntimeError('ego spawn failed')
    actors.append(vehicle)
    if a.moving: vehicle.apply_control(carla.VehicleControl(throttle=0.25))
    for _ in range(50 if a.moving else 10): world.tick()
    velocity = vehicle.get_velocity()
    report['speed_before_mps'] = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
    if a.moving and report['speed_before_mps'] < 0.5: raise RuntimeError('vehicle did not accelerate')
    bp = world.get_blueprint_library().find('sensor.other.imu')
    pose = carla.Transform(carla.Location(x=-1.4))
    ref = world.spawn_actor(bp, pose, attach_to=vehicle); actors.append(ref)
    qref = queue.Queue(); ref.listen(qref.put_nowait)
    samples=[]
    for _ in range(4):
        frame=world.tick(); samples.append(get_frame(qref, frame))
    test = world.spawn_actor(bp, pose, attach_to=vehicle); actors.append(test)
    qtest=queue.Queue(); test.listen(qtest.put_nowait)
    frame_before=world.get_snapshot().frame
    attempt=seed(test, samples[-2].transform.location, samples[-1].transform.location)
    if attempt.returncode != 0: raise RuntimeError('history seed rejected: '+attempt.stderr)
    if world.get_snapshot().frame != frame_before: raise RuntimeError('world advanced during history seed')
    duplicate=seed(test, samples[-2].transform.location, samples[-1].transform.location)
    if duplicate.returncode != 1: raise RuntimeError('duplicate seed was not rejected')
    comparisons=[]
    for _ in range(3):
        frame=world.tick(); reference=get_frame(qref,frame); restored=get_frame(qtest,frame)
        rv, tv = values(reference), values(restored)
        comparisons.append({'frame': frame, 'reference': rv, 'seeded': tv,
                            'max_abs_difference': max(abs(x-y) for x,y in zip(rv,tv))})
    after_tick=seed(test, samples[-2].transform.location, samples[-1].transform.location)
    if after_tick.returncode != 1: raise RuntimeError('seed after physics tick was not rejected')
    report['frames']=comparisons
    report['max_abs_difference']=max(r['max_abs_difference'] for r in comparisons)
    if not all(math.isfinite(x) and abs(x)<100 for row in comparisons for x in row['seeded'][:3]):
        raise RuntimeError('seeded acceleration implausible')
    if report['max_abs_difference'] > .1: raise RuntimeError('seeded and reference IMUs differ by more than tolerance')
    report['matched']=True
except Exception as exc:
    report['error']={'type':type(exc).__name__,'message':str(exc)}
    raise
finally:
    for actor in reversed(actors):
        if actor.is_alive:
            if actor.type_id.startswith('sensor.'): actor.stop()
            actor.destroy()
    a.output.write_text(json.dumps(report,indent=2)); print(json.dumps(report))
