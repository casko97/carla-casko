# Controlled Traffic Manager lifecycle prefix experiment

This research probe reconstructs an explicitly commanded actor lifecycle by replaying the prefix from the beginning of a fresh episode. It does not serialize Traffic Manager (TM) internals or make a checkpoint portable. It is not connected to the feedback trigger pipeline and is not a Bench2Drive or VAD rollout.

The controlled Town02 setup uses synchronous 0.05 s ticks, seed 0, fixed props and weather, `-CheckpointFixedNoSleep`, an expert vehicle and TM traffic. It records six VAD RGB cameras, an overhead camera, GNSS and IMU; speed is computed by projecting velocity onto the forward direction rather than using the benchmark's speedometer thread. The journal adds a new TM vehicle before prefix tick 6 and removes the original TM vehicle before tick 13. After 21 prefix ticks the probe captures the guarded same-episode checkpoint and continues for 60 ticks with recorded expert controls. There are no lifecycle changes after the boundary.

The journal validates actor identities, configurations, lifecycle transitions, ordering and per-frame controls before replay. The controlled caller owns all ticks and actor mutations. The event functions check that the world frame does not change during each operation, but a failed sequence is not transactionally rolled back. This is not a general-purpose capture of benchmark actor events. Run these probes only against a disposable dedicated server: they reload the world and require `--confirm-dedicated-server`.

## Observed results, 2026-12-03

The source experiment in `outputs/feedback_closed_loop/carla_tm_lifecycle_recorded2_20261203` reproduced sampled prefix state, boundary and 60 continuation frames exactly in a fresh episode on the same server. Its continuation GNSS, IMU and projected speed differences were zero. The surviving TM actor traveled about 18.65 m during continuation; the smallest sampled vehicle-center distance was 18 m. This does not exercise close interactions or collisions.

A separate process reconstructed the saved, digest-checked source on a freshly started server, with results in `outputs/feedback_closed_loop/carla_tm_lifecycle_saved_replay_20261203`. Sampled state matched throughout the 21-frame prefix, at the boundary, and throughout the 60-frame continuation. GNSS, IMU and projected speed component differences were zero for both prefix and continuation. The source report predates the explicit history-frame field, so the replay inferred the 20-frame source-only history from the validated prefix and checked the video length. The 4-second H.264 comparison shows real source and reconstructed front-camera footage; the first second shows only the source. Its left panel is re-encoded from the saved source video. Camera pixels are not an acceptance criterion and differ (the mean absolute difference was about 5.49 on the 0–255 scale for the continuation panels).

The probes compare the sampled state represented in their reports and the listed navigation measurements, not every simulator variable. They do not restore sensor queues, contact state, ScenarioRunner state, policy state or arbitrary actor changes, and they do not prove deterministic collision behavior or safe production checkpointing. Retain the report, recipe, reference and video together; replay verifies their recorded SHA-256 digests before connecting.

## Running

Start the matching CARLA build on a dedicated rendered server with `-CheckpointFixedNoSleep`, then provide the CARLA Python egg, example modules and this script directory on `PYTHONPATH`. The following commands use separate output directories and a free TM port:

```sh
python probe_checkpoint_tm_lifecycle.py --port 56000 --tm-port 11640 \
  --confirm-dedicated-server --output-dir /path/to/source
python probe_checkpoint_tm_lifecycle_saved_replay.py --port 56000 --tm-port 11641 \
  --confirm-dedicated-server --source /path/to/source --output-dir /path/to/replay
```

For an independent-server check, shut down the source server and start a fresh matching server before the second command. The experiment assumes exclusive control of both servers and their TM ports.

## Stopped-ego following variant

Pass `--close-following` to the source probe to spawn the replacement TM vehicle 10.5 m behind the stopped ego and hold the ego on the brake for the 60-tick continuation. The same ordered lifecycle prefix, sensor suite and six-metre center-distance guard apply. The guard is a rough experiment boundary, not a collision detector. The variant still does not restore TM internals, contact state, ScenarioRunner, sensor queues or a policy, and cannot prove that the TM's braking was caused by the ego without a controlled alternative.

On 2026-12-03, the source experiment in `outputs/feedback_closed_loop/carla_tm_interaction_20261203` matched sampled prefix, boundary and 60 continuation frames exactly in a new episode; reported GNSS, IMU and projected speed differences were zero. During continuation the surviving TM vehicle approached from about 10.3 m to 9.2 m behind the stopped ego, initially accelerated, then applied full braking. The smallest sampled center distance across all actors and frames was 7.5 m, between the two traffic vehicles in the prefix. This is not a contact test. The exploratory source used a 4.8 m distance guard; the consolidated implementation retains the original, stricter 6 m guard. The separate repeat using the consolidated implementation is in `outputs/feedback_closed_loop/carla_tm_interaction_refactored_20261203` and also matched exactly.

A saved-source replay on a restarted server succeeded in `outputs/feedback_closed_loop/carla_tm_interaction_saved_replay_retry_20261203`: sampled state and navigation components matched for the prefix, boundary and continuation. The server had also seen an earlier failed reconstruction attempt: `carla_tm_interaction_saved_replay_20261203` stopped with a script-version mismatch while the scripts were being consolidated; it did not reach the continuation comparison. The retry loaded a new episode and used the validated saved recipe. Its 80-frame, 20 fps H.264 video decodes, but shows the front camera, so the following car behind the ego is generally not visible. The saved source panel is re-encoded; camera pixels differ and are not used for acceptance.

To reproduce, use the commands above with `--close-following` added to the first command. The replay automatically recognizes that source scope. A stronger next test would compare a moving-ego branch against this held-ego branch with an overhead view and explicitly measured TM responses; collision or real Bench2Drive scenario reconstruction remains a separate problem.
