# Controlled VAD sensor-attached checkpoint experiment

`checkpoint_vad_sensor_experiment.prepare_running_checkpoint` is an explicit
experimental wrapper around the existing restricted reactive-TM checkpoint
workflow. It accepts exactly six VAD RGB cameras, the separate overhead RGB
camera, GNSS and IMU attached to the expert vehicle. The benchmark speedometer
is a pseudo sensor and is not a CARLA actor. Camera and navigation parameters
match the controlled VAD sensor definitions and the local leaderboard wrapper
(including per-tick GNSS/IMU and seeds 0/1).

The wrapper checks unique sensor IDs, types, parent actor, expected numeric
attributes and relative mount transforms. Its checkpoint coordinator holds a
per-instance sensor-ID allowlist, verifies the visible sensor set at capture
and restore, and keeps the existing checks for vehicles, fixed props, weather,
episode and frame. It never modifies the default coordinator's sensor guard or
uses a process-wide monkeypatch. The default `prepare_running_checkpoint` still
rejects sensor actors. The recipe is tagged with experimental camera and
navigation configuration; ordinary reactive reconstruction rejects it.

The capture reads a controlled boundary and updates the existing native
same-episode checkpoint slots. It is not an atomic world transaction. If a
capture or restore fails, slot or actor state may already be partially changed;
discard the controlled session. The caller must own all ticks and mutations,
initialize the world and TM via the restricted setup, preserve every applied
ego action from setup, and maintain fixed props and weather. CARLA actor lists
can be stale until a tick after spawning; same-frame checks do not prevent
concurrent mutations within that frame.

**This does not serialize or restore sensor queues, image pixels, navigation
sensor RNG state, the benchmark speedometer thread, VAD hidden state, contacts,
actor lifecycle, or ScenarioRunner state.** The existing seven-camera recipe
is not yet supported by a fresh-episode reconstruction API; the standard
reconstruct path intentionally rejects experimental sensor recipes. It must
not be enabled for normal VAD/Bench2Drive feedback collection.

## Controlled verification

`probe_checkpoint_vad_sensor_experiment.py` is a mutating research probe: it
loads Town02 on a dedicated server, freezes map props using the existing
restricted setup, spawns an expert vehicle, one TM vehicle and the sensor
suite, then captures and restores a same-episode checkpoint. It requires
`--confirm-dedicated-server`. It checks that the default guard rejects the
attached sensors, captures without advancing the source frame, and compares
sampled vehicle, TM-control, traffic-light and weather state for twelve
same-control ticks before and after restore. The nine sensor streams are read
at matching frame IDs; six camera dimensions and the overhead dimensions are
checked. Sensor values and image pixels are not compared.

On 2026-11-27, one controlled run with the local source-built server and
`-CheckpointFixedNoSleep` passed: 20 brake-prefix ticks, 12 source and 12
restored throttle ticks, 44 frame-aligned outputs per sensor, exact sampled
continuation state, and a minimum sampled vehicle-center separation of
15.55 m. A second fresh-server run repeated the same check and recorded a
12-frame front-camera comparison. There was no tested contact. This is
evidence for those restricted cases only, not a fresh-server *restore* or a
complete simulator snapshot.

Optional `--video` writes an H.264 side-by-side front-camera clip from frames
captured during the source and restored continuations; a JPEG intermediate is
used. The clip is diagnostic and pixel equality is not an acceptance criterion.

```sh
PYTHONPATH=/path/to/carla.egg:/path/to/PythonAPI/examples python \
  probe_checkpoint_vad_sensor_experiment.py --port 56000 --tm-port 10600 \
  --confirm-dedicated-server --output /tmp/sensor-checkpoint-report.json \
  --video /tmp/sensor-checkpoint-comparison.mp4
```
