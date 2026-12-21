# Changelog

All notable changes to MarineSat are listed here. Versions follow [Semantic Versioning](https://semver.org/).

## [1.0.1] - 2026-12-21 (release candidate)

Packaging fix. No change to the physical models, equations, controllers, estimators, solvers, default parameters,
metrics or results: the article examples reproduce the raw telemetry of 1.0.0 bit for bit.

- Packaging: the component library and the reference, satellite and visual assets moved from `data/` to
  `src/marine_sat_sim/resources/` (bytes unchanged) and are installed with the package, so a regular
  (`pip install .`), wheel or sdist installation finds them like an editable one. Files are resolved through
  `marine_sat_sim.locations`; `outputs/` and `launcher/logs/` are created in the source checkout, in
  `MARINESAT_WORKSPACE` if set, or otherwise in the working directory (previously in the folder above
  `site-packages` for a regular installation).
- The wheel ships the derived visual meshes and the Kenney `License.txt` files; the original third-party model files stay
  in the repository and the source distribution only. `THIRD_PARTY_NOTICES.md` is a licence file of the wheel.
- `MANIFEST.in` added; the source distribution now contains tests, examples, docs and `veriler/`.

## [1.0.0] - 2026-12-20

First public release.

- Time-domain simulation of irregular waves, six-degree-of-freedom vessel response with radiation memory, a
  two-axis moving-base pedestal with drives and sensors, a controller, and a geostationary or SGP4-propagated
  satellite target.
- Typed project files, seeded batch experiments with replicate statistics, hashed run records and an optional
  graphical interface.
- Element sets: 18th Space Defense Squadron, USSPACECOM, via Space-Track.org (retrieved 2026-12-20; see
  `THIRD_PARTY_NOTICES.md`).
- Licensed under GPL-3.0-only; third-party components keep their own licences (`THIRD_PARTY_NOTICES.md`).
