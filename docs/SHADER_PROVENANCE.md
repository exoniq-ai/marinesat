# Shader, QML and HLSL provenance

Scope: the eleven GLSL, QML and HLSL source files of MarineSat, and the HLSL embedded as a string in
`visualization/antenna_unreal.py`. All of them are display code. None is read by the
simulation (`core`, `control`, `sensors`, `satellite`, `vessel`, `hydrodynamics`, ...): the shaders are loaded only by
`gui/scene.qml` (Qt Quick 3D), `visualization/ocean_surface.hlsl` only by the optional Unreal bridge
(`visualization/unreal_ocean.py`, which no other module imports), and `antenna_unreal.py` is imported only by
`visualization/presentation_frame.py` (for the mount table `MOUNTS_CM`) and by tests; its material code runs only inside
Unreal Engine. Simulation results, telemetry and metrics do not
depend on these files.

Licence of every file listed here: GPL-3.0-only, as part of MarineSat (`LICENSE.txt`).

The repository history (single squashed commit for these files) does not record who wrote each file, and no
file carries a header. The origin column therefore states what is known from the file contents and from searches, not
a claim about authorship. Items marked "author confirmation" are in the final section.

## 1. Files re-implemented in release 1.0.1

Four files used a widely circulated one-line sine hash (`fract(sin(dot(p, vec2(12.9898, 78.233))) * 43758.5453)`
and the `127.1 / 311.7` variant of the same idiom). That idiom is common shader folklore with no single canonical
author or licence, so it was replaced rather than relied on.

| File | Purpose | Origin before 1.0.1 | Change in 1.0.1 |
| --- | --- | --- | --- |
| `src/marine_sat_sim/gui/assets/shaders/ocean_gpu.frag` | Sea-surface appearance: foam, ripples, wind streaks (display only) | sine hash `hash12` under a value-noise / fbm built on it | `hash12` now returns an integer-hash value in [0, 1); `vnoise` and `fbm` unchanged |
| `src/marine_sat_sim/gui/assets/shaders/fish.vert` | Tail undulation of the decorative fish | same sine hash for the per-fish phase | phase from the same integer hash of the bit pattern of the fish position |
| `src/marine_sat_sim/visualization/ocean_surface.hlsl` | Optional Unreal Engine sea material (custom node body) | `hash` with `127.1 / 311.7` constants, value noise built on it | `hash` replaced by the integer hash; `value`, `fbm` and all callers unchanged |
| `src/marine_sat_sim/visualization/antenna_unreal.py` (string `_SURFACE_CODE`) | Optional Unreal Engine material of the antenna parts: roughness and normal detail (custom node body) | twelve inline `frac(sin(dot(..., float2(127.1, 311.7))) * 43758.5453)` lookups (and the `269.5 / 183.3`, `419.2 / 371.9` variants) in three value-noise layers | the same integer hash as `ocean_surface.hlsl` in a `MarineNoise` struct; the three layers are decorrelated by integer lattice offsets instead of different sine constants; marker `POLISH_20260923B` became `POLISH_20261221`, so that `_material_is_current` rebuilds materials made with the old code |

### The replacement hash

Written for MarineSat, no code taken from any source. A two-lane 32-bit mixer on unsigned integers:

```
a  = x * 0x9c7d3bef
a ^= a >> 13
a += y * 0xc3c14963
a ^= a >> 14
a *= 0x4b2dd079
a ^= a >> 13
a *= 0x63b19cbf
a ^= a >> 15
value = float(a >> 8) / 16777216        # 24 bits, exact in float32, range [0, 1)
```

Design record (reproducible): the structure (multiply, xor-shift, add the second lane, xor-shift, multiply, xor-shift,
multiply, xor-shift) is the usual shape of integer mixers; the four odd multipliers and four shift counts were drawn
from Python's `random` generator seeded with 20261221 (200 candidates, shifts in 13..17, 11..15, 14..18, 11..17) and the candidate
with the smallest worst-case avalanche deviation was kept (flipping any one of the 64 input bits changes every
output bit with probability within 0.024 of 0.5, 4000 random inputs per bit). The script is
`hash_design.py` in the release-candidate work record; the statistics of the result (uniform mean 0.5001, standard
deviation 0.2888, flat 10-bin histogram, neighbour correlation 0.001 and -0.002, value noise inside [0, 1] and
continuous) are in `hash_stats_output.txt` of the same record.

Language notes:

- The Qt Quick 3D custom shaders (`MAIN()` / `VARYING` form) are translated by Qt's shader tools to GLSL 4.40 (and
  to HLSL and SPIR-V through the RHI), which have `uint` arithmetic and `floatBitsToUint`.
- The HLSL file is the body of an Unreal custom material node; `uint` arithmetic is Shader Model 4 and later.
  It was compile-checked as a function body wrapped in a pixel shader with the Windows SDK `fxc` (`-T ps_5_0`): the
  previous and the new body both compile without errors or warnings. It was not run in Unreal Engine.
- The embedded body of `antenna_unreal.py` was checked the same way (wrapped in a pixel shader, `fxc -T ps_5_0`): the
  previous and the new body compile without errors or warnings; it was not run in Unreal Engine.
- Values differ from the sine hash, so the noise pattern (foam patches, ripple detail, the phase offset of each fish)
  changes; its character (smooth value noise in [0, 1], same call signatures, same scales) does not.
  Fig. 2 of the SoftwareX article was re-captured with the new shaders for this reason.

## 2. Files not rewritten: evidence-based assessment

Checks applied to each file: no copyright, licence, URL or "adapted from" text; none of the well-known hash constants
(`43758`, `12.9898`, `127.1`, `0.1031`, `78.233`, `311.7`); no sine hash; identifiers and uniforms specific to the
project (`componentData`, `vesselX`, `windDir`, `fishTime`, `oceanTime`, `reference_surface_v2`); standard
mathematics only where it appears. These are searches over the repository text and public web searches for distinctive
expressions; they do not prove authorship and do not replace the author confirmation below.

| File | Purpose | What was found | Assessment |
| --- | --- | --- | --- |
| `gui/BenchComponent.qml` (35 lines) | Representative engineering geometry of a component (Qt Quick 3D `Model`, material, `Repeater3D`) | Qt's documented API only; bound to the project's component data; no external text or markers | no third-party code identified |
| `gui/EngineeringAssembly.qml` (52 lines) | Reference nodes of the antenna axes and cable ends for visual checks | project-specific node names and data; no external text | no third-party code identified |
| `gui/ServiceFasteners.qml` (38 lines) | Fastener travel and turns in service mode | project-specific; states that torque and tolerance mechanics are not modelled | no third-party code identified |
| `gui/assets/shaders/fish.frag` (15 lines) | Fish colour sinking toward the water colour with depth; matte | `mix` / `clamp` only | trivial; no distinctive content |
| `gui/assets/shaders/ocean_gpu.vert` (123 lines) | Wave height, Gerstner horizontal displacement from a wave table, normal, Jacobian foam indicator, damping at the hull waterline | Gerstner displacement and the Jacobian are textbook mathematics; the wave table, the mapping to `reference_surface_v2` and the hull half-width function are project structure; no copied block, no hash | no third-party code identified; standard formulae only |
| `gui/assets/shaders/water.frag` (10 lines) | Legacy simple water colour | Fresnel term `pow(1 - n.v, 3)` (textbook), colour constants | trivial; no distinctive content |
| `gui/assets/shaders/water.vert` (10 lines) | Legacy sum of three sine waves | sum of sines with project uniforms (`heading`, `hs`, `time`) | trivial; no distinctive content |
| `gui/scene.qml` (893 lines) | Main Qt Quick 3D scene: camera, vessel, ocean, ocean life, wind instruments, antenna, overlays | imports only Qt modules; project-specific property names and data bindings throughout; no external text | no third-party code identified; the whole-file origin (author, AI tools) is for the author to state |

The Monahan whitecap relation used in `ocean_gpu.frag` (`W = 3.84e-6 * U^3.41`, written there through Hs) is a published
scientific formula, cited as such; the code around it is project-specific.

## 3. Author confirmation still required

Nothing in the repository or in the tools available shows who wrote each of the files, so the following statement can be
made only by the author. It is deliberately left unsigned here:

> I confirm that the GLSL, QML and HLSL files of MarineSat (listed in `docs/SHADER_PROVENANCE.md`) were written by me
> or, under my direction, with the AI-assisted tools declared in the article (ChatGPT, Claude, Claude Code), for this
> project; that I copied no code from another project, example or website other than the idioms named above, which
> were replaced in release 1.0.1; and that I release them under GPL-3.0-only as part of MarineSat.

If any file contains material taken from Qt examples or documentation, another project or a website, that material
and its licence must be named here before release. Legal assessment of the status of AI-assisted code is a matter for
the author's counsel and is not decided by this note.
