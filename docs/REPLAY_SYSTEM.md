# Replay system

0.4.1 replays use the upgraded vessel, actual antenna joints, spectral ocean,
lighting/HUD and display settings. Ocean geometry is evaluated at the exact row
timestamp, including backwards seeks; a paused replay cannot drift independently.
Quality and camera changes never resample or rewrite raw engineering records.

The three prepared visual demos have individual same-stem metadata files. The old
0.3 sweep directory has only one moderate metadata file; copying that unchanged
beside light/rougher data would be incorrect. The 0.4.1 generator reconstructs
per-case Hs/Tp from the original sweep and checks the resulting wave elevation at
every recorded timestamp before writing new demo copies. The original 0.3 files
remain byte-for-byte unchanged.

File -> Replay CSV, or Welcome -> Replay Results. The current 0.3 hydrodynamic
results work without rerunning physics. Required channels include all six pose
coordinates, actual AZ/EL, target AZ/EL, both motor currents and pointing error.
Missing channels, empty files, nonfinite data and non-increasing time fail clearly.
Absent channels are not filled with invented motion.

Metadata loads from same-stem `.metadata.json` first, then directory `metadata.json`.
Recorded wave components or a recorded JONSWAP configuration recreate the SAME
deterministic realization. Without wave metadata, dynamic ocean is unavailable,
not replaced by unrelated randomness. CSV rows remain authoritative.

Run/Resume plays, Pause freezes the cursor, Stop returns to start, Reset exits
replay. Timeline slider seeks to an exact saved sample at or immediately before
the requested time. A separate accumulated presentation clock avoids losing time
to sample quantization. No interpolation of angles or inferred states is applied.
Speed changes do not alter data; replay MAX is explicitly implemented as10x.

3D and plots follow the cursor; Data/export retain the full replay record. Plots
show history to the cursor. Numerical validation displayed in the Validation tab
is saved baseline evidence, not certification of any arbitrary replay file.
