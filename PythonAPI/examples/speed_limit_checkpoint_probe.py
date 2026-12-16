import argparse
import json
from pathlib import Path
import carla

parser = argparse.ArgumentParser(description='Diagnostic same-actor speed-limit checkpoint round trip')
parser.add_argument('--port', type=int, default=60900)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
output = args.output
if output.exists(): raise FileExistsError(output)
client = carla.Client('127.0.0.1', args.port)
client.set_timeout(90)
world = client.get_world()
settings = world.get_settings()
assert world.get_map().name.endswith('Town02') and settings.synchronous_mode and abs(settings.fixed_delta_seconds - .05) < 1e-8
actor = None
report = {'training_ready': False, 'scope': 'same actor speed-limit checkpoint', 'error': None, 'observed': []}
try:
    actor = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.mini.cooper_s_2021'), world.get_map().get_spawn_points()[0])
    if actor is None: raise RuntimeError('spawn failed')
    for _ in range(10): world.tick()
    saved = actor.get_speed_limit()
    if not actor.save_physics_checkpoint(): raise RuntimeError('save failed')
    report['saved_speed_limit_kmh'] = saved
    signs = list(world.get_actors().filter('traffic.speed_limit.*'))
    for sign in signs:
        t = sign.get_transform()
        p = t.transform(sign.trigger_volume.location)
        actor.set_transform(carla.Transform(carla.Location(x=p.x, y=p.y, z=p.z + .5), t.rotation))
        for _ in range(3): world.tick()
        value = actor.get_speed_limit()
        report['observed'].append({'sign': sign.type_id, 'speed_limit_kmh': value})
        if value != saved: break
    else: raise RuntimeError('could not change speed limit using sign triggers')
    report['changed_speed_limit_kmh'] = value
    if not actor.restore_physics_checkpoint(): raise RuntimeError('restore failed')
    world.tick()
    report['restored_speed_limit_kmh'] = actor.get_speed_limit()
    if report['restored_speed_limit_kmh'] != saved: raise RuntimeError('speed limit did not restore')
    report['matched'] = True
except Exception as exc:
    report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
    raise
finally:
    if actor is not None and actor.is_alive: actor.destroy()
    output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report))
