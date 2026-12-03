# Controlled TM hold-versus-move comparison

`probe_checkpoint_tm_branches.py` tests whether a nearby Traffic Manager (TM) actor responds differently to two scripted ego continuations after reconstructing the same saved lifecycle prefix. It is an experiment, not a simulator snapshot, benchmark scenario, or policy rollout. It reloads the world three times and is only safe on a dedicated server. The source must be a successful `--close-following` lifecycle experiment; the saved recipe, reference and source video hashes are checked by `read_source` before server connection.

For hold, move and repeated move, the probe replays the saved 21-tick actor lifecycle and ego-control prefix in separate episodes. Each must match the saved sampled prefix and checkpoint boundary, plus GPS, IMU and projected speed. It then applies 60 ticks of brake 1.0 for hold and throttle 0.6 for each move. The hold continuation is compared to the saved source and the two move continuations are compared to each other, requiring exact equality of sampled states and navigation. The report lists TM control and vehicle position differences between hold and move; video pixels are not compared. State files are saved for independent inspection. All three branches use the same `-CheckpointFixedNoSleep` build, fixed props, weather, TM seed and declared seven-camera/navigation sensor suite. There are no lifecycle changes after the boundary.

The overhead footage uses the RGB camera attached to the ego at 50 m. The left panel is the hold reconstruction and the right panel the moving reconstruction. The first 20 frames show only the hold reconstruction before the anchor; this is reconstructed footage, not the original recorded source. After that, both panels show 60 live continuation frames, annotated with distance and the following TM vehicle's controls. Since each camera follows its ego, apparent background motion differs between panels.

## Observed result, 2026-12-03

Using `outputs/feedback_closed_loop/carla_tm_interaction_refactored_20261203` as source, the experiment at `outputs/feedback_closed_loop/carla_tm_hold_move_final_20261203` matched sampled prefix and boundary in each of three fresh episodes. The hold continuation matched its saved source; the repeated move continuation matched the first move. All reported GPS, IMU and projected-speed component errors were zero. First TM throttle and brake differences occurred at continuation tick 34 (1.7 seconds at 0.05 seconds per tick), with maximum throttle difference 0.85 and brake difference 1.0. The largest ego and TM position differences between branches were 6.54 m and 2.23 m; minimum sampled center distances after the anchor were 9.20 m and 9.20 m respectively. The 80-frame, 20 fps H.264 video decoded successfully and shows both cars.

An earlier attempt, `carla_tm_hold_move_20261203`, stopped before comparison due to a helper import-path conflict. The corrected retry, `carla_tm_hold_move_retry_20261203`, succeeded; the final run repeats it with a corrected pre-anchor video label.

The experiment supports a controlled interaction comparison, not a proof of restored TM internal state or complete causality for all traffic. The distance guard is not a collision detector. Sensor queues and RNG state, contacts, ScenarioRunner, arbitrary actors, benchmark routes and policy states are not restored. This single scene is not evidence that collisions or full Bench2Drive events reproduce, nor is it training-ready data.

## Running

Start the matching rendered checkpoint-enabled CARLA build with `-CheckpointFixedNoSleep`; provide the CARLA Python egg, example modules and script directory on `PYTHONPATH`. Use an exclusively controlled disposable server, a free TM port, and a new output directory:

```sh
python probe_checkpoint_tm_branches.py --source /path/to/close-following-source \
  --port 57000 --tm-port 11660 --confirm-dedicated-server --output-dir /path/to/output
```
