# Mini Pupper 4Q (sku4q)

The Mini Pupper 4Q is the SKU1's legs and MD-300-150 servo modules on a body holding an Arduino UNO Q and its expansion
board, with the yellow head and screen. Its thigh axes are 100.1 mm apart front to rear (the SKU1's: 97.1 mm); the legs,
joints, knee tendons, servo signs and stand are the SKU1's. The media carrier board and the camera are optional
accessories and not part of the model.

The model files (`pupper.xml`, `scene.xml`, `servo_map.json`, `parts/`, `urdf/`, `meshes/`, `SHA256SUMS`) are made by
`cad/sku_4q/build_sku4q.py` from the 4Q's STEP assembly and the SKU1's model; `cad/sku_4q/build_report.json` records what
it measured.

## Masses

The masses in `pupper.xml` are the SKU1's CAD budget (about 361 g in all). The 4Q weighs **424 g**, its front pair of
feet 203 g and its rear pair 180 g, its left and right pairs 220 g each, on level scales: its centre of mass is 4.27 mm
in front of the base origin (the SKU1's is 4.30 mm behind) and on the midline between the feet.
`measured/sku4q_masses_424g.json` holds them, made by `mp4_sim.robot.weighing`; in height the SKU1's measured centre of
mass stands in until the 4Q is weighed with one end raised (`docs/ROBOTS.md`).

```python
from mp4_sim.robot import model

spec = model.get_spec(legs=model.Legs(robot="sku4q"))
m = spec.compile()
print(round(m.body_mass.sum(), 4))    # 0.424 (kg)
```

## Calibration and joint limits

`measured/sku4q_contract.json` is the calibration of the 4Q unit its policies are trained for: the offsets its web app
shows (Settings > Calibration: FL +9 +10 +6, FR -5 +13 +20, RL -4 +15 -11, RR -4 -6 +2; abduction, hip, knee) on the
SKU1's signs and stand. `measured/sku4q_joint_limits.json` and `measured/sku4q_hip_envelope.json` are the SKU1's, the
legs being the same, with each potentiometer's track ends recomputed at the 4Q's calibration. Another 4Q unit needs its
own calibration file (`docs/ROBOTS.md`, "Adapting to another unit").

## What stands in for a measurement

`mp4_sim.robots.SKU4Q.provisional`: the SKU2's IMU mount and noise profile, the SKU1's joint limits and hip envelope,
and the SKU1's centre-of-mass height.
