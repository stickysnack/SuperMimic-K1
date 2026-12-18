<h1 align="center">SuperMimic · Booster K1</h1>
<p align="center"><strong>Whole-body motion tracking in MuJoCo Warp</strong><br>
22 actuated joints · 136,024 training clips · 2,600 test clips</p>

<p align="center"><a href="README.zh-CN.md">中文</a> &nbsp; / &nbsp; <a href="media/k1-400k.mp4">Watch all five motions</a> &nbsp; / &nbsp; <a href="docs/experiment.md">Train &amp; evaluate</a> &nbsp; / &nbsp; <a href="results/k1-400k.json">Test records</a></p>

<p align="center"><a href="media/k1-400k.mp4"><img width="100%" src="media/preview.gif" alt="High jump and jump turn: reference on the left, simulated K1 on the right"></a><br>
<sub>REFERENCE &nbsp; / &nbsp; SIMULATED POLICY AT 400K &nbsp; · &nbsp; High jump → Jump turn</sub></p>

What happens after the feet leave the ground? Watch the landing, then the first
step out of the turn. Both panels use the same 22-joint K1 model. The left
follows the retargeted motion directly; the right is driven by one learned
policy in simulation.

The [full video](media/k1-400k.mp4) continues with a fast cross-step turn,
mambo kicks and hip-hop footwork. These are selected examples, not a random
sample. The reference is a robot trajectory, not raw human motion capture.

## Motion on the physical K1

| Slow walk · CMU 132_47 | Dance · LAFAN1 dance1_subject3 |
| :---: | :---: |
| ![Walk: target and measured posture](media/walk-telemetry.gif) | ![Dance: target and measured posture](media/dance-telemetry.gif) |
| Reference → measured posture | Reference → measured posture |

In each pair, the right figure replays joint angles and IMU orientation from
an earlier K1 hardware trial. Both roots are fixed for comparison. These are
telemetry reconstructions, not camera footage or tests of the 400k checkpoint.
They show limb timing, not ground contact, drift or balance.

## Simulation benchmark

At **400,000 iterations**, the policy finished **2,595 of 2,600** test clips
without triggering the root-height or tilt termination. Completion is not a
pose-accuracy test. A robot can stay upright and still land in the wrong place.

| Test statistic | Value |
| --- | ---: |
| Clips completed | 99.81% |
| Mean fraction of each clip covered | 99.89% |
| Mean tracked-body error, root translation removed | 1.58 cm |
| Mean tracked-body error, world frame | 5.76 cm |
| Foot / hand position error, world frame | 6.66 / 5.96 cm |

The five early terminations came from a box step-up and its mirror, a
handstand transition and its mirror, and a running turn. The names identify
the motions, not the cause of failure. Inspect the [per-clip records](results/k1-400k.json)
or recompute the table with Python alone:

```bash
python verify_results.py
```

## What changed for K1

- [Robot model interface](src/supermimic/envs/k1_robot.py): joint order, actuator groups, rest pose, contact geometry and 23 tracked bodies.
- [Kinematics](src/supermimic/kinematics/mujoco_fk.py): the world model uses the K1 MJCF rather than a fixed G1 skeleton.
- [Policy inputs](src/supermimic/training/loop.py): 720 history values and a separate 540-value motion goal, without the extra nine anchor-pose values. The policy emits 22 actions.

This is a **simulation source and evaluation release**. The video and metrics
work without a GPU. Training requires a compatible K1 model and packed motions;
rerunning the benchmark also requires a checkpoint. These external inputs are
not bundled. The results do not establish hardware reliability.

## Lineage

Adapted from Yuxi Liu's [SuperMimic-Reproduced](https://github.com/CuboiLeo/SuperMimic-Reproduced),
an independent implementation of [SuperMimic](https://arxiv.org/abs/2610.28480).
We use [mjlab](https://github.com/mujocolab/mjlab), MuJoCo Warp and K1 conventions
from [booster_mjlab](https://github.com/IntelligentRoboticsLab/booster_mjlab).
The evaluation uses retargeted BONES-SEED motions. See [MIT license](LICENSE)
for software terms; external assets and datasets remain subject to their own terms.
