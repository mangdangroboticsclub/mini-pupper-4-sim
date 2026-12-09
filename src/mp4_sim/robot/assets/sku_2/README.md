# SKU2: masses

The masses in `pupper.xml` come from the CAD export (about 361 g in all). They are not the robot's: the SKU2 weighs
**630.5 g** (battery and hood in). The weighed masses are in `measured/sku2_masses.json`.

The simulator applies them when it loads the model with `mp4_sim.robot.model.get_spec`: each servo module and each
leg get their weighed masses, the base takes the rest, inertias scale with the masses, and the base's centre of mass is
set so that the whole robot's matches the one measured on scales.

```python
from mp4_sim.robot import model

spec = model.get_spec()
m = spec.compile()
print(round(m.body_mass.sum(), 4))    # 0.6305 (kg)
```

Loading `pupper.xml` directly (the MuJoCo viewer, `mujoco.MjModel.from_xml_path`) gives the CAD masses. The file is
left as exported because the policies trained on it record its sha256. How the masses were measured: `docs/ROBOTS.md`.
