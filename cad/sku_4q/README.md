# The Mini Pupper 4Q's model files

`build_sku4q.py` makes the 4Q's model files in `src/mp4_sim/robot/assets/sku_4q/` from its STEP assembly and the SKU1's
model (the 4Q is the SKU1's legs on the UNO Q body); its docstring says how. `build_report.json` is what it measured in
the STEP: the hips' position, how well the SKU1's servo module fits each of the 4Q's (RMS, mm), how far the four hip
axes are from the SKU1's leg geometry, the body's collision box and the head's display box. `tests/test_sku4q.py`
checks the package against it.

```bash
pip install cadquery-ocp trimesh fast-simplification scipy
python cad/sku_4q/build_sku4q.py --step path/to/assembly.STEP --face path/to/face.png \
    --masses src/mp4_sim/robot/assets/sku_4q/measured/sku4q_masses_424g.json
```

The STEP is not in the repository. After a rebuild, record the new files' hashes in `src/mp4_sim/robots.py` (the
`SKU4Q` entry) and the pinned compiled-model hashes in `tests/test_sku4q.py`, and run the tests.
