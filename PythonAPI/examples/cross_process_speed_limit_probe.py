import argparse
import hashlib
import json
from pathlib import Path
import carla

p = argparse.ArgumentParser(description='Diagnostic fresh-process portable speed-limit transfer')
p.add_argument('--phase', choices=('capture', 'restore'), required=True)
p.add_argument('--port', type=int, required=True)
p.add_argument('--directory', type=Path, required=True)
a = p.parse_args()
a.directory.mkdir(parents=True, exist_ok=True)
payload_path = a.directory / 'vehicle-checkpoint.bin'
source_path = a.directory / 'source.json'
result_path = a.directory / (a.phase + '-result.json')
if result_path.exists() or (a.phase == 'capture' and (payload_path.exists() or source_path.exists())):
    raise FileExistsError('refusing to overwrite an existing probe result')
client = carla.Client('127.0.0.1', a.port)
client.set_timeout(90)
world = client.get_world()
settings = world.get_settings()
if not (world.get_map().name.endswith('Town02') and settings.synchronous_mode and abs(settings.fixed_delta_seconds - .05) < 1e-8):
    raise ValueError('requires dedicated synchronous 20 Hz Town02 world')
actor = None
report = {'phase': a.phase, 'training_ready': False, 'error': None}
try:
    x, y, yaw = (69.7853, 109.4863, .23) if a.phase == 'capture' else (134.859, 105.347, -179.99)
    transform = carla.Transform(carla.Location(x=x, y=y, z=.75), carla.Rotation(yaw=yaw))
    actor = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.mini.cooper_s_2021'), transform)
    if actor is None: raise RuntimeError('vehicle spawn failed')
    for _ in range(10): world.tick()
    report['speed_before_kmh'] = actor.get_speed_limit()
    build_id = 'speed-limit-checkpoint-test-v3'
    if a.phase == 'capture':
        if report['speed_before_kmh'] != 30.0: raise RuntimeError('source did not reach expected 30 km/h limit')
        if not actor.save_physics_checkpoint(): raise RuntimeError('save failed')
        data = actor.export_physics_checkpoint(build_id)
        with payload_path.open('xb') as f: f.write(data)
        source = {'speed_limit_kmh': report['speed_before_kmh'], 'sha256': hashlib.sha256(data).hexdigest(),
                  'build_id': build_id, 'bytes': len(data)}
        source_path.write_text(json.dumps(source, indent=2))
        report.update(source)
    else:
        source = json.loads(source_path.read_text())
        data = payload_path.read_bytes()
        if source['sha256'] != hashlib.sha256(data).hexdigest() or source['build_id'] != build_id:
            raise ValueError('source payload metadata mismatch')
        if report['speed_before_kmh'] == source['speed_limit_kmh']:
            raise RuntimeError('target limit must differ before restore')
        if not actor.import_physics_checkpoint(data, build_id, True): raise RuntimeError('import failed')
        if not actor.restore_physics_checkpoint(): raise RuntimeError('restore failed')
        world.tick()
        report['speed_after_kmh'] = actor.get_speed_limit()
        report['matched'] = report['speed_after_kmh'] == source['speed_limit_kmh']
        if not report['matched']: raise RuntimeError('restored speed limit differs')
except Exception as exc:
    report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
    raise
finally:
    if actor is not None and actor.is_alive: actor.destroy()
    result_path.write_text(json.dumps(report, indent=2))
    print(json.dumps(report))
