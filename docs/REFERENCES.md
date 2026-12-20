# References and Model Provenance

## Milestone 0.3 sources checked on 2026-09-11

- W. E. Cummins, *The Impulse Response Function and Ship Motions*, October 1962,
  report 1661. [MIT archive record](https://dome.mit.edu/handle/1721.3/49049?show=full).
- [WEC-Sim official theory](https://wec-sim.github.io/WEC-Sim/main/theory/theory.html):
  Cummins, A_inf, cosine-transform radiation kernel and complex excitation.
- [WEC-Sim official tutorials](https://wec-sim.github.io/WEC-Sim/main/user/tutorials.html):
  public RM3/OSWEC candidates; NOT imported. RM3 is multi-body, not a single ship.
- [WEC-Sim BEMIO/advanced features](https://wec-sim.github.io/WEC-Sim/dev/user/advanced_features.html):
  hydrodynamic array definitions; normalization must be explicitly adapted.
- [Capytaine export documentation](https://capytaine.org/stable/user_manual/export_output.html):
  future solver-export adapters; no Capytaine dependency or hull solve added.

No published hull coefficient values are claimed. The actual shipped source is
`hydrodynamics/fixture.py`: explicit analytic exponential-memory oscillators.
See HYDRODYNAMIC_SEAKEEPING for why public WEC data was not sliced into an
unsupported single-body “vessel benchmark”. Existing Fossen reference below
supports body-frame kinematics, not the missing vessel-specific hydro coefficients.

References support model selection; they do not supply missing vessel-specific coefficients automatically. Every implemented model should later record edition, equation/table, applicability range, parameter source, and verification test beside its configuration schema.

## Marine craft dynamics and coordinates

1. T. I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, 2nd ed., Wiley, 2021. Companion model summary: <https://www.fossen.biz/html/marineCraftModel.html>.
2. SNAME, “Nomenclature for Treating the Motion of a Submerged Body Through a Fluid,” Technical and Research Bulletin No. 1-5, 1950. Coordinate signs must be reconciled with this project's normative convention.
3. NIMA, *Department of Defense World Geodetic System 1984, Its Definition and Relationships with Local Geodetic Systems*, TR8350.2, 3rd ed., Amendment 1, 2000. Used as the basis for WGS 84 geodetic/ECEF definitions.

## Waves and environmental loading

4. W. J. Pierson Jr. and L. Moskowitz, “A Proposed Spectral Form for Fully Developed Wind Seas Based on the Similarity Theory of S. A. Kitaigorodskii,” *Journal of Geophysical Research*, vol. 69, no. 24, pp. 5181-5190, 1964, doi: <https://doi.org/10.1029/JZ069i024p05181>.
5. K. Hasselmann et al., *Measurements of Wind-Wave Growth and Swell Decay During the Joint North Sea Wave Project (JONSWAP)*, Deutsches Hydrographisches Institut, 1973. Archived report: <https://airsea.ucsd.edu/wp-content/uploads/sites/10/2019/10/Jonswap-Hasselmann1973.pdf>.
6. W. E. Cummins, “The Impulse Response Function and Ship Motions,” David Taylor Model Basin Report 1661, 1962. Future radiation-memory model; not part of Milestone 0.1.

## Antenna stabilization and supplied project literature

7. Y. Wang, M. Soltani, D. M. A. Hussain, and R. M. Christensen, “Design and Implementation of Attitude Stabilization System for Marine Satellite Tracking Antenna,” *Electronics*, vol. 7, no. 12, 2018, article 391, doi: <https://doi.org/10.3390/electronics7120391>. A local copy is present as `Design_and_Implementation_of_A.pdf`.
8. Y. Wang, M. Soltani, and D. M. A. Hussain, “Attitude Stabilization of Marine Satellite Tracking Antenna Using Model Predictive Control,” *IFAC Journal of Systems and Control*, vol. 17, 2021, article 100173, doi: <https://doi.org/10.1016/j.ifacsc.2021.100173>. A local copy is present in the repository.
9. J. Guo et al., “Research on Digital Modeling of the Impact of Ocean Environment for Shipborne TT&C Antennas,” *2026 IEEE 9th World Conference on Computing and Communication Technologies*, 2026, doi: <https://doi.org/10.1109/WCCCT69960.2026.11549561>. A licensed local copy is present; its reported coupled-environment results are not adopted as generic model coefficients.

The supplied stabilization papers support separation of position/velocity loops, actuator constraints, model identification, and HIL validation. They do not justify reusing their product-specific performance limits or stepper-motor plant as the initial DC-motor plant.

## RF propagation

10. ITU-R P.618-14, “Propagation Data and Prediction Methods Required for the Design of Earth-Space Telecommunication Systems,” 2023: <https://www.itu.int/rec/R-REC-P.618-14-202308-I/en>.
11. ITU-R P.676, “Attenuation by Atmospheric Gases and Related Effects.” The in-force revision must be recorded when implemented.
12. ITU-R P.838, “Specific Attenuation Model for Rain for Use in Prediction Methods.” The in-force revision must be recorded when implemented.

## Control, motors, and validation

13. K. J. Aström and T. Hägglund, *Advanced PID Control*, ISA, 2006.
14. P. C. Krause, O. Wasynczuk, S. D. Sudhoff, and S. Pekarek, *Analysis of Electric Machinery and Drive Systems*, 3rd ed., Wiley-IEEE Press, 2013.
15. ASME V&V 10, *Standard for Verification and Validation in Computational Solid Mechanics*. Its conceptual separation of verification, validation, and uncertainty informs the project process; domain-specific acceptance criteria remain to be defined.

## Provenance rule

Milestone 0.2 rigid-body derivation: Lynch and Park, *Modern Robotics*, Cambridge
University Press (2017), Chapter 8, <https://modernrobotics.northwestern.edu/chapters/chapter8/>;
Tedrake, *Underactuated Robotics*, Multi-Body Dynamics,
<https://underactuated.mit.edu/multibody.html>. The exact implemented Jacobian,
moving-base recursion and virtual-work mapping are derived in
`MOVING_BASE_ANTENNA_DYNAMICS.md`. No robot-specific parameter set is reused.

When code is added, each model's docstring/design note must reference the exact convention used. A citation without parameter provenance is insufficient. Manufacturer/bench/sea-trial parameters must be stored with units, frame/reference point, date, method, uncertainty if known, and quality tag.

## Orbit propagation

16. `sgp4==2.25`, MIT License, Brandon Rhodes, https://pypi.org/project/sgp4/.
    Implements Vallado / Spacetrack Report No. 3 SGP4. Output is **TEME of date**,
    not GCRF and not ITRF. MarineSat uses `sgp4.propagation.gstime` for the
    TEME→PEF rotation; polar motion is not modeled. See
    [ORBIT_FRAME_CONVENTIONS.md](ORBIT_FRAME_CONVENTIONS.md).
17. Element sets: 18th Space Defense Squadron, USSPACECOM, via Space-Track.org,
    https://www.space-track.org (retrieved 2026-12-20; first obtained from
    CelesTrak, https://celestrak.org/NORAD/elements/). Public
    two-line elements are time-tagged mean elements, not timeless truth. Each
    MarineSat orbital asset records source URL, retrieval time, TLE epoch, and
    payload SHA-256.

