# Tutorial: rebuild the design and change a dimension

You need Python 3.12, because CadQuery does not install on 3.14.

1. Install the package.

   ```bash
   pip install -e ".[cad,notebooks,dev]"
   ```

2. Build. It takes a few minutes.

   ```bash
   python scripts/build_detail_design.py
   ```

   The last line reports solids, mass, CG, checks and clashes. The script
   exits with 1 if a check fails or two parts overlap.

3. Open `out/detail/step/tailsitter_detail_assembly.step` in any CAD viewer.

4. In `config/detail_design.yaml`, set `d_strut` to `[8.0, 6.0]` and build
   again with `--no-drawings`. The strut tube check fails, which shows why
   the strut is a solid 10 mm rod.

5. Restore the value and run the tests.

   ```bash
   pytest tests/test_detail_design.py
   ```
