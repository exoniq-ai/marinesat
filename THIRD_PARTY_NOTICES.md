# Third-party notices

MarineSat's own source code is copyright EXONIQ and licensed under GPL-3.0-only (`LICENSE.txt`); EXONIQ plans a
separate commercial licence, which will not cover the third-party material below. That material comes from third
parties and keeps the licence stated for it.

## Distributed with the repository

| Material | Where | Origin | Licence |
| --- | --- | --- | --- |
| SY Carola hull scan (`SY_Carola.stl`) and its converted display mesh | `src/marine_sat_sim/resources/assets/visual-acquired/original/`, `src/marine_sat_sim/resources/assets/visual-acquired/derived/` | Scottish Maritime Museum, Scanning The Horizon, via Wikimedia Commons | CC0 1.0 |
| Satellite dish model (`Satelite_Dish_Large.stl`) and its converted display mesh | `src/marine_sat_sim/resources/assets/visual-acquired/original/`, `src/marine_sat_sim/resources/assets/visual-acquired/derived/` | RichardEdwards, via Wikimedia Commons | CC0 1.0 |
| "Kloofendal 43d Clear Puresky" sky image (HDR, tone-mapped JPEG, converted PNG) | `src/marine_sat_sim/resources/assets/visual-acquired/original/`, `src/marine_sat_sim/gui/assets/environment/` | Poly Haven, https://polyhaven.com/a/kloofendal_43d_clear_puresky | CC0 1.0 |
| Kenney "Space Kit" and "Watercraft Kit" | `src/marine_sat_sim/resources/assets/visual-acquired/original/kenney_*` | Kenney, https://www.kenney.nl | CC0 1.0 (`License.txt` in each folder) |
| Iridium NEXT two-line element sets, unchanged | `src/marine_sat_sim/resources/assets/orbit-sgp4/` | Element sets: 18th Space Defense Squadron, United States Space Command (USSPACECOM), via Space-Track.org (https://www.space-track.org), retrieved 2026-12-20 (gp_history, epochs 13-14 September 2026) | basic SSA data, redistributed under the USSPACECOM blanket approval with citation; not under the GPL; see the note below |
| Files of the Marine Systems Simulator (MSS) at a pinned revision | `veriler/acquired/mss/` | Marine Systems Simulator, https://github.com/cybergalactic/MSS | MIT, Copyright (c) 2004 Thor I. Fossen (`LICENSE` in the folder); file headers are kept |
| `Wave_init.m` of the MSS (exception to the MIT row above) | `veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/interpretation_sources/SIMULINK/init/` | Thor I. Fossen and Tristan Perez, Marine Systems Simulator | GPL-3.0-or-later, Copyright (C) 2008 Thor I. Fossen and Tristan Perez (file header); compatible with the GPL-3.0-only release, not covered by any EXONIQ commercial licence |
| 19 WAV sound files of the interface | `src/marine_sat_sim/gui/assets/audio/` | synthesised by the project's own code (see `manifest.json` in the folder); no recorded or third-party sound | GPL-3.0-only, as the code that generates them |
| Shader sources (GLSL, QML, HLSL) | `src/marine_sat_sim/gui/assets/shaders/`, `src/marine_sat_sim/gui/*.qml`, `src/marine_sat_sim/visualization/*.hlsl` | written for the project; per-file assessment in `docs/SHADER_PROVENANCE.md`. The widely circulated one-line sine hash in `fish.vert`, `ocean_gpu.frag`, `ocean_surface.hlsl` and the HLSL string of `visualization/antenna_unreal.py` was replaced in 1.0.1 by an integer hash written for MarineSat (an earlier three-line hash in `ocean_gpu.frag` that matched a published third-party function was already removed in 1.0.0). No third-party code was identified in the other eight files; the author's statement of originality is still to be given (final section of `docs/SHADER_PROVENANCE.md`) | GPL-3.0-only, as part of MarineSat (author confirmation of the origin of the files pending) |
| Component reference values (motors, gearboxes, encoders, inertial units, wind sensors, antennas) | `src/marine_sat_sim/resources/component_library/` | numeric values transcribed from the manufacturers' public pages; the source link is stored with each value | factual data; no datasheet or CAD file is redistributed |
| Geostationary slot and antenna reference values | `src/marine_sat_sim/resources/assets/geo-reference/`, `src/marine_sat_sim/resources/assets/antenna-reference/` | values transcribed from operator and manufacturer pages | factual data; no source media are redistributed |

Note on the element sets:

- **Space-Track element sets.** The 80 element sets in `src/marine_sat_sim/resources/assets/orbit-sgp4/iridium-next.tle.txt` are data of the
  18th Space Defense Squadron, USSPACECOM, retrieved from Space-Track.org on 2026-12-20 (class `gp_history`, the query
  URL is in `iridium-next.receipt.json`). Lines 1 and 2 are copied unchanged. They are not covered by the GPL-3.0-only
  licence of this repository. Space-Track's documentation (https://www.space-track.org/documentation#/odr) states that
  USSPACECOM has given express blanket approval to redistribute basic SSA data, such as TLEs, accessed via
  Space-Track.org, conditioned on appropriate citation; the citation is the table row above. Users of these data
  should cite the same source. Earlier development versions used the same element sets from CelesTrak
  (https://celestrak.org); the Space-Track records have the same NORAD numbers and epochs and differ only in the
  formatting of the printed values (last-digit rounding, the sign of a zero exponent and the checksum), which moves SGP4 positions by at most 1.43 m within two days of the epoch.

Notes on provenance that are not yet settled:

- **Qt Quick 3D.** The graphical interface uses the QtQuick3D, QtQuick3D.Helpers and QtQuick3D.Particles3D modules of
  Qt. These modules are available only under GPL-3.0 (with the Qt GPL exception where stated) or a Qt commercial
  licence; they are not available under the LGPL. Distributing the interface under the GPL-3.0-only licence of this
  repository is consistent with that; a closed or commercial distribution of the interface requires a Qt commercial
  licence. The package metadata of PySide6 itself lists LGPL-3.0, GPL-2.0 and GPL-3.0, which applies to the other Qt
  modules used (Core, Gui, Widgets, Svg, Quick, Multimedia), not to Qt Quick 3D.

The EXONIQ commercial licence does not cover any third-party component listed here.

Product and company names in the component library are trademarks of their owners and are used only to identify
the source of the values.

## Not distributed with the repository

- `FDIRadMod.m` of the Marine Systems Simulator (originally at
  `veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/radiation_sources/FDI/FDIRadMod.m`), with its receipt:
  not distributed. The header names Tristan Perez (NTNU, 2009) as the author and carries no copyright or licence
  statement, while the Marine Systems Simulator as a whole is MIT (Copyright (c) 2004 Thor I. Fossen). The file was
  not read at run time.
- `s175.mat`, `s175ABC.mat` and `input.hyd`, with their receipts, in
  `veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/HYDRO/vessels_shipx/s175/`: not distributed. They are
  vessel data calculated with ShipX/VERES; the right to redistribute that data could not be verified, although the
  repository that held them is MIT. The code mentions `s175` only as a text label of a reference-only hull; the
  examples of the article use a synthetic fixture. Tests that read the file are skipped. The pinned MSS files that
  remain stay under the MIT licence of the Marine Systems Simulator.
- "Research Vessel II" by gogiart (https://skfb.ly/pEr86, CC BY 4.0): neither the original archive nor the meshes and
  textures converted from it are distributed. The file names of some textures point to stock-photo or retail-product
  images whose redistribution right could not be verified. Without the model, the interface draws the generic
  procedural hull of the project code (see `docs/ASSET_PROVENANCE.md`). Tests that need the model are skipped.
- "USS Marijem Bet - Military Cargo Ship" by Mixmamo.studio (https://skfb.ly/pCMv8, CC BY 4.0), referenced by the
  visual catalogue for an external renderer.
- The catalogue pictures of the component panel and the application icon. The interface shows a placeholder when a
  picture is missing.
- The NASA "Blue Marble: Next Generation" image (credit: NASA Earth Observatory), which
  `visualization/earth_visual.py` describes as the Earth texture of the external renderer.

## Python packages (installed as dependencies, not bundled)

| Package | Licence |
| --- | --- |
| NumPy | BSD-3-Clause |
| SciPy | BSD-3-Clause |
| Matplotlib | Matplotlib licence (PSF-based) |
| pydantic | MIT |
| pydantic-core (dependency of pydantic) | MIT |
| sgp4 | MIT |
| PySide6 (Qt for Python), optional | LGPL-3.0-only or GPL-2.0-only or GPL-3.0-only (package metadata); the Qt Quick 3D modules only GPL-3.0-only or Qt commercial (see above) |
| pyqtgraph, optional | MIT |
| h5py, optional (`export` extra, HDF5 export of experiments) | BSD-3-Clause |
| pytest, pytest-cov, development only | MIT |

The packages above pull in further dependencies (for example contourpy, kiwisolver, pillow, fonttools, packaging, python-dateutil); they
are installed by pip, are not bundled in this repository, and carry BSD, MIT, Apache-2.0 or HPND licences.
