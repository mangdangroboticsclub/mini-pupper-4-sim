# Mini Pupper v4 Simulator

The simulation foundation for the Mini Pupper v4 quadruped: robot models of the SKU2, the SKU1 and the Mini Pupper 4Q
with the data measured on the robots, the servo calibration and joint limits, fitted models of the MD-300-150 servo module, and
simulation environments for [mjlab](https://github.com/mujocolab/mjlab) on MuJoCo Warp (scene, sensors, terrain, plant
randomisation).

## The robots

| | Mini Pupper 4 (SKU1) | Mini Pupper 4+ (SKU2) | Mini Pupper 4Q (SKU4Q) |
|---|---|---|---|
| In simulation | <img src="docs/media/sku1.png" width="320" alt="SKU1 standing in simulation"> | <img src="docs/media/sku2.png" width="320" alt="SKU2 standing in simulation, with the optional lidar"> | <img src="docs/media/sku4q.png" width="320" alt="Mini Pupper 4Q standing in simulation"> |
| Body | short | long | short, 3.0 mm longer between the thigh axes |
| Electronics | ESP32 | Raspberry Pi 5 + ESP32 | Arduino UNO Q + expansion board |
| Weighed mass | 413.4 g | 630.5 g | 424 g (front / rear 53 / 47 %) |
| Calibration | `sku1_contract.json` | `sku2_contract.json` | `sku4q_contract.json` |
| Joint limits | traced by hand on the robot (`sku1_joint_limits.json`, `sku1_hip_envelope.json`) | traced by hand on the robot (`sku2_joint_limits.json`, `sku2_hip_envelope.json`) | the SKU1's (the same legs) at the 4Q's calibration (`sku4q_joint_limits.json`, `sku4q_hip_envelope.json`) |

The weighed masses are applied when the model is loaded with `mp4_sim.robot.model.get_spec`; each `pupper.xml` on its
own carries CAD masses (about 361 g). See the README in each robot's folder under `src/mp4_sim/robot/assets/`.

The Mini Pupper 4Q is the SKU1's legs and MD-300 servo modules on the UNO Q body, modelled bare (its media carrier board
and camera are optional accessories, not part of the model). Its model files are made from its STEP assembly by
`cad/sku_4q/build_sku4q.py`; its masses file from kitchen scales by `mp4_sim.robot.weighing`
([docs/ROBOTS.md](docs/ROBOTS.md)).

## Requirements

- [uv](https://docs.astral.sh/uv/) 0.12.7 or newer. The installer fetches Python 3.12 if needed.
- The simulation environments (`mp4_sim.envs`): Linux or Windows with an NVIDIA GPU and driver 580 or newer.
- CPU mode (the robot models, calibration, joint limits and servo models on plain MuJoCo, without CUDA): Linux,
  Windows, or macOS 14+ on Apple silicon.

## Install

```bash
git clone https://github.com/mangdangroboticsclub/mini_pupper_4_sim.git && cd mini_pupper_4_sim
bash scripts/install/install.sh                    # GPU or CPU mode, picked automatically (--mode cpu forces CPU)
.venv/bin/python -m pytest tests                   # GPU tests are skipped without CUDA
```

On Windows: `powershell -ExecutionPolicy Bypass -File scripts\install\install.ps1`. Installer options and pins are in
[docs/INSTALL.md](docs/INSTALL.md). Run the commands without an inherited `PYTHONPATH` (prefix them with
`env -u PYTHONPATH` if your shell sets one).

## Use

```python
from mp4_sim import robots
from mp4_sim.calibration import Contract
from mp4_sim.robot import model

robot = robots.get("sku1")                              # or "sku2", "sku4q"
spec = model.get_spec(legs=model.Legs(robot="sku1"))    # MjSpec: weighed masses, IMU, sphere feet
m = spec.compile()
d = model.stand_data(m, robot)                          # the calibrated stand pose
c = Contract.load(robot=robot)                          # servo signs, stand, firmware units

from mp4_sim.envs.scene import SceneOptions, scene_cfg  # GPU install
scene = scene_cfg(SceneOptions(robot="sku1", terrain="rough", num_envs=1024))
```

Nothing in the package keeps a current robot: pass it to each function (left out, it is the SKU2). `scene_cfg` returns the mjlab scene and the
plant's randomisation events; a task adds its observations, actions, rewards and terminations on top.

## The RL skills built on it

[mini_pupper_4_rl](https://github.com/mangdangroboticsclub/mini_pupper_4_rl) trains and evaluates a walker and a get-up policy
on these environments, with `--robot sku2|sku1|sku4q`, and ships the SKU2 and SKU1 policies that run on the robots (the
4Q's are trained from scratch with its recipes). It installs
this package at a tagged release and checks the hashes of the files its policies were exported for.

## What is where

```
src/mp4_sim/
  calibration.py    servo calibration: stand, signs, offsets, firmware units (numpy only, no other mp4_sim import)
  limits.py         measured joint limits: loading, joint ranges, applying them to a model
  robots.py         the robots (sku2, sku1, sku4q): their files and recorded sha256
  robot/            the robot model (model.py), firmware kinematics, servo maps, the masses file from weighings
                    (weighing.py); assets/ per SKU: MJCF, meshes, URDF, servo map, measured data (see
                    robot/assets/README.md)
  actuators/        BAM (Better Actuator Models), vendored, with the MD-300-150 fits; the GPU servo (mjlab) and the
                    CPU servo bank (plain MuJoCo)
  envs/             scene_cfg (robot, sensors, terrain, randomisation events), terrain, spawns on terrain, the hood
                    attachment, centre-of-mass height, contact edits for falls, measured sensor noise, a MuJoCo Warp
                    patch; data/: measured staircases and the height map of a 3D-printed test tile
scripts/install/    installers (Linux/macOS, Windows) and the post-install check
cad/                the SKU2's URDF and meshes as exported from CAD (reference; the package doesn't read them), and
                    sku_4q/: the tool that makes the 4Q's model files from its STEP, and its record
docs/               INSTALL, ROBOTS
tests/              model and data hashes, compiled-model fingerprints, calibration, limits, servo models, terrain,
                    GPU scene smoke tests, wheel contents
```
