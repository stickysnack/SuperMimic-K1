<h1 align="center">SuperMimic · Booster K1</h1>
<p align="center"><strong>Whole-body motion tracking in MuJoCo Warp</strong><br>
22 actuated joints · 136,024 training clips · 2,600 test clips</p>

<p align="center"><a href="README.zh-CN.md">中文</a> &nbsp; / &nbsp; <a href="media/k1-400k.mp4">Watch all five motions</a> &nbsp; / &nbsp; <a href="docs/experiment.md">Train &amp; evaluate</a> &nbsp; / &nbsp; <a href="results/k1-400k.json">Test records</a></p>

Deployment code: [SuperMimic Deploy K1](https://github.com/stickysnack/supermimic_deploy_K1) *(private repository; access required)*.

<p align="center"><a href="media/motion-studies.mp4"><img width="100%" src="media/hero.gif" alt="K1 dancing in simulation: disco, Orange Justice and jive"></a><br>
<a href="media/motion-studies.mp4"><strong>▶ Motion Studies · 33 s · Watch with sound</strong></a> &nbsp; / &nbsp; <a href="media/k1-400k.mp4">Full side-by-side replay</a></p>

Watch the raised arm in the disco opener, then the alternating knee bends
in Orange Justice. At **00:15.76**, the jive sequence pairs the retargeted
reference (left) with the 400k policy (right). At **00:25.04**, Orange
Justice returns at half speed.

| Film cue | Motion | Root-relative error | World-frame foot error |
| --- | --- | ---: | ---: |
| 00:04 | Retro disco | 0.77 cm | 2.10 cm |
| 00:07.76 | Orange Justice | 2.14 cm | 5.02 cm |
| 00:15.76 | Jive | 2.67 cm | 6.06 cm |

These are selected simulation excerpts. The opening and closing shots run at
half speed. The film uses the split torso and materials from [booster_mjlab](https://github.com/IntelligentRoboticsLab/booster_mjlab/tree/main/src/booster_mjlab/robots/booster_k1/xmls) with the training model's remaining meshes. The numbers
are full-clip means from the [benchmark](results/k1-400k.json), not measurements
of individual steps. The [additional five-motion comparison](media/k1-400k.mp4) shows a different selection.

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
The evaluation uses K1 motions that **we retargeted ourselves** from the
[BONES-SEED](https://huggingface.co/datasets/bones-studio/seed) motion source.
Thanks to the BONES team for publishing the motion source and documentation.
The original BONES-SEED files are not redistributed here.

## What is released

| Item | Status |
| --- | --- |
| K1 SuperMimic training and evaluation source | Released |
| 400k benchmark records and videos | Released |
| Final 410k policy | [Download .pt · 32.7 MB](https://github.com/stickysnack/SuperMimic-K1/releases/download/v0.1.0/SuperMimic-K1-410k.pt) |
| K1-retargeted clips and retargeting pipeline | Not released |
| Original BONES-SEED data, robot meshes and deployment service | Not redistributed |

The [410k policy](docs/experiment.md#final-policy) is for inference and evaluation,
not training resumption. The videos and benchmark above use **400k**, not 410k.
Prepare your own compatible motion packs from authorized data. See [MIT
license](LICENSE) for software terms; external assets and datasets remain
subject to their own terms.
