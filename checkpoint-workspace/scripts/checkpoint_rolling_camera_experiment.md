# Controlled rolling checkpoint with an RGB camera

`checkpoint_rolling_camera_experiment.py` is an experiment, not a supported
checkpoint API. It tests one passive RGB camera, fixed overhead or rigidly mounted at the ego front, alongside a manually
controlled ego and one reactive Traffic Manager vehicle. It locally replaces
only the experiment process's checkpoint guard with a guard that permits that
one camera; the production coordinator continues to reject sensors. The experimental recipe includes camera configuration, not internal sensor state.
The experiment reloads that configuration from the selected recipe and recreates
the camera before replaying the complete initialization prefix and compares captured
vehicle state, traffic controls and traffic lights. It also captures the actual
frame-synchronized RGB output on both runs. Exact pixel equality is reported
separately and is not a requirement for vehicle-state equality.

Use only a dedicated GPU-rendered server matching this CARLA worktree and
Python API; the script reloads its world. For example, after setting the
matching `PYTHONPATH` and starting that server:

```sh
python checkpoint-workspace/scripts/checkpoint_rolling_camera_experiment.py \
  --camera-view ego-front --port 47000 --tm-port 9700 --output /tmp/camera-experiment-new
```

The output includes `checkpoint.json`, `report.json`, `original.mp4`,
`reconstructed.mp4` and `side_by_side.mp4`. Both videos use real camera frames
captured during simulation and are aligned to corresponding physics ticks.

The selected experimental recipe records the chosen attachment, transform and fixed
camera attributes. The ordinary reconstruction API rejects this experimental
recipe rather than ignoring its camera. Only this test validates and recreates
it; the recipe is not a general sensor restore API.

This does not establish support for arbitrary dynamic cameras, camera settings or timing changes, multiple sensors, GNSS/IMU, walkers, ScenarioRunner,
policy inference or arbitrary checkpoint restoration. GPU image values may
vary even if vehicle state matches. Sensor lifecycle, calibration, frame
latency and model observation history require separate investigation before
using this in Bench2Drive or enabling it in the feedback pipeline.

## Controlled result (2026-11-25)

One Town01 run selected a checkpoint 5.95 seconds before the synthetic trigger
and compared 199 continuation frames. The reconstructed boundary and the
sampled vehicle, vehicle-control and traffic-light trace matched exactly. None
of the raw RGB frames were byte-identical; mean absolute RGB component error
was 0.155 on a 0–255 scale (worst frame mean: 0.213). These numbers describe
this one fixed-camera run and do not establish deterministic image output.

## Ego-front result (2026-11-25)

With one rigid camera attached to the ego, another controlled Town01 run
selected a checkpoint 5.95 seconds before the synthetic trigger. The checkpoint
boundary and sampled vehicle, control and traffic-light trace matched exactly
across 199 continuation frames. None of the raw RGB frames were byte-identical;
the average absolute RGB component error was 0.210 on the 0–255 scale, and the
largest individual frame's mean error was 0.574. The ego moved during the
continuation. This does not verify the temporal input history or behavior of a
policy, and the earlier experiment did not store camera configuration in its checkpoint recipe.

## Saved camera recipe result (2026-11-25)

A controlled ego-front run selected a rolling recipe 5.95 seconds before the
synthetic trigger. The experiment wrote the exact selected bytes, checked their
SHA-256 digest, reloaded and validated the file, and used its camera fields to
recreate the sensor before prefix replay in the same process. The boundary and
sampled state trace matched exactly across 199 continuation frames. RGB frames
were not byte-identical; mean absolute component error was 0.210 on a 0–255
scale (largest frame mean: 0.585). This does not test a separate-process restore
or serialize sensor internals or model temporal state.
