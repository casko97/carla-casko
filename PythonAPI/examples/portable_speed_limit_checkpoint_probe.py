import argparse
import json
from pathlib import Path
import carla

parser = argparse.ArgumentParser(description='Diagnostic portable vehicle speed-limit round trip')
parser.add_argument('--port', type=int, default=60900)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
OUT = args.output
if OUT.exists(): raise FileExistsError(OUT)
client = carla.Client('127.0.0.1', args.port)
client.set_timeout(90)
world = client.get_world()
settings = world.get_settings()
assert world.get_map().name.endswith('Town02') and settings.synchronous_mode and abs(settings.fixed_delta_seconds - 0.05) < 1e-8
blueprint = world.get_blueprint_library().find('vehicle.mini.cooper_s_2021')
actors = []
report = {'training_ready': False, 'scope': 'two-vehicle same-build portable speed-limit probe', 'error': None}
try:
    for x, y, yaw in ((69.7853, 109.4863, 0.23), (134.859, 105.347, -179.99)):
        transform = carla.Transform(carla.Location(x=x, y=y, z=0.75), carla.Rotation(yaw=yaw))
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is None:
            raise RuntimeError('vehicle spawn failed')
        actors.append(actor)
    for _ in range(10):
        world.tick()
    before = [a.get_speed_limit() for a in actors]
    report['speed_limits_before_kmh'] = before
    if before[0] == before[1]:
        raise RuntimeError('spawn locations did not yield different speed limits')
    source, target = actors
    if not source.save_physics_checkpoint():
        raise RuntimeError('source checkpoint save failed')
    build = 'speed-limit-checkpoint-test-v3'
    data = source.export_physics_checkpoint(build)
    report['portable_bytes'] = len(data)
    if not target.import_physics_checkpoint(data, build, True):
        raise RuntimeError('target checkpoint import failed')
    if not source.destroy():
        raise RuntimeError('source destroy failed')
    actors.remove(source)
    if not target.restore_physics_checkpoint():
        raise RuntimeError('target restore failed')
    world.tick()
    report['speed_limit_after_restore_kmh'] = target.get_speed_limit()
    report['matched'] = report['speed_limit_after_restore_kmh'] == before[0]
    if not report['matched']:
        raise RuntimeError('restored speed limit differs')
except Exception as exc:
    report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
    raise
finally:
    for actor in actors:
        if actor.is_alive:
            actor.destroy()
    OUT.write_text(json.dumps(report, indent=2))
    print(json.dumps(report))
