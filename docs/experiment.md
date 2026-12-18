# Reconstructing the K1 experiment

## Inputs

Use Linux, Python 3.12 and a CUDA-capable PyTorch environment. The project pins
the mjlab revision used in the training bootstrap. From the repository root:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -e .
python train.py --help
```

Use only trusted `.pt` files: the training and evaluation loaders deserialize
Python objects. The following paths are examples, not downloads.

| Input | Contract |
| --- | --- |
| `assets/robot.xml` | K1 MJCF plus its meshes. `Trunk` root, 22 ordered joints, tracked hand and foot links and named foot collisions. See [robot definitions](../src/supermimic/envs/k1_robot.py). |
| `data/train.pt`, `data/test.pt` | Separate 50 Hz compact motion packs. Each contains `ref`, `names`, `starts`, `lengths`, `root_body_name="Trunk"` and should include `joint_names` in K1 order. |
| `assets/k1.pt` | Policy weights, configuration and iteration for evaluation. |

`ref` has 57 columns per frame: root position (3), quaternion (wxyz, 4),
joint positions (22), world linear and angular root velocities (3 each),
and joint velocities (22). Starts are zero-based frame offsets. Do not pass
human joint angles or a 29-joint G1 library directly. The model XML used by
the archived run had SHA-256 `a89410e6a6458927ca964a70ade3e321368a509ffcc5bcf596a0ebf6fa193c4f`.

## Final policy

```bash
mkdir -p assets
curl -fL https://github.com/stickysnack/SuperMimic-K1/releases/download/v0.1.0/SuperMimic-K1-410k.pt -o assets/k1.pt
echo '5e7976ef5376f2de623b6266978ca9d096991cbfa9289201cdf6afd0692b4600  assets/k1.pt' | sha256sum -c -
```

The 410,000-iteration policy takes 720 history values and 540 goal values
without an anchor pose and emits 22 actions. It omits trainer and optimizer
state and cannot be used with `--resume`. The robot model and motion packs
are separate inputs. The retargeting pipeline is not included.

## Training

```bash
python train.py --model assets/robot.xml --library data/train.pt \
  --envs 24576 --batch 8192 --iterations 320000 --run-name k1-original
```

This describes the first stage, not a single uninterrupted 400k run.
The original training pack contained 136,024 clips. The run was later extended.
`--resume` accepts a compatible checkpoint; match its configuration and
learning-rate schedule before extending a run. The launcher does not infer a
new schedule from its filename. Smaller GPUs may require fewer environments
and a smaller batch. Checkpoints are scheduled every 500 iterations.

The actor consumes ten history frames (720 values) and ten reference frames
of 54 values each: 22 joint offsets, 22 velocities, projected gravity (3),
root angular velocity (3), heading-frame linear velocity (3) and height (1).
No extra relative anchor pose is concatenated.

## Independent evaluation

```bash
python evaluate.py --model assets/robot.xml --library data/test.pt \
  --checkpoint assets/k1.pt --batch 512 --out runs/eval-410k
```

Use a new output directory. Each environment starts at frame zero of its
assigned clip. Noise and domain randomization are off. A clip ends at its
boundary or on a height/tilt termination. Terminal auto-reset states are not
position samples. Errors are averaged over valid steps within each clip, then
equally across clips. Root-relative errors subtract translation, not heading.
Mirrors count as separate clips. The split is not claimed to be subject-disjoint.

The archived **400k** benchmark used a different checkpoint, with SHA-256
`f5fb685071350aeb471858418fce663a1e63cfd0f4ddfc2960e19d1f5661d810`.
The [archived report](../results/k1-400k.json) predates these portable launchers.
Recomputing the statistics is not a fresh simulation run.

## Source history

The recovered runtime was a source snapshot without Git metadata.
[Upstream revision ba61053](https://github.com/CuboiLeo/SuperMimic-Reproduced/tree/ba6105349069bf040f1fdad60873d13138d505a2)
is a comparison point, not a verified fork commit. The K1 release excludes
machine-specific orchestration, unrelated robot adapters and deployment services.
