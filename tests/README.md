# Tests

Run the suite from the repository root in an environment installed with `pip install -e ".[gui,dev]"`:

```
python -X utf8 -m pytest -q
```

The tests cover the physics units, the controller laboratory, experiment and manifest records and interface
components. Tests of interface components create Qt objects and need PySide6. Reference data are in `tests/data/`;
`tests/test_mss_source.py` reads the pinned Marine Systems Simulator file `s175.mat`, which is not distributed (the right to redistribute the ShipX data could not be verified), so its two tests are skipped.

Twenty-one test functions (30 test cases) depend on inputs that are not distributed: records of earlier development
runs under `outputs/`, the catalogue pictures of the interface, the author's Unreal Engine project, the
"Research Vessel II" model (four tests that read its mesh; without it the interface draws the generic procedural hull,
which `tests/test_vessel_model_not_distributed.py` checks; five more tests skip themselves for the same reason,
`test_r3_visual_asset.py` once and `test_recovery_wind_mount.py` four times, so nine tests skip without the model), and the ShipX data of the S175 hull (the two tests of
`tests/test_mss_source.py`).
`tests/conftest.py` skips each of them while its input is absent and names the missing input in the skip reason
(`pytest -rs`). A further 28 cases skip themselves: 26 look for the same development records and two controller
variants do not design on the test fixture.

Some stored values are hashes of computed floats and depend on the NumPy version. Tests that compare them run only
with NumPy 2.3.5, the version of the reference environment; `tests/conftest.py` skips the two run-fingerprint cases of
the advanced mode with other versions, and a few tests skip themselves in the same way.

Reference result of this repository state (Windows 11, Python 3.12, fresh environment installed with
`pip install -e ".[gui,dev]" -c constraints-reference.txt`): 2639 passed, 63 skipped, 0 failed, about 20 to 60 minutes.
