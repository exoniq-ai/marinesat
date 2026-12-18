# Scenario system

`ScenarioDefinition`, schema 1, separates sea state, wind, GEO longitude, duration and initial-condition policy from hardware/controller configuration. Hs is metres, Tp seconds, gamma dimensionless and stored headings radians. The wizard displays scenario heading in degrees and converts it explicitly. Sweep keys use the stated SI units, including radians for heading.

Initial conditions currently mean the existing acquired-alignment fixture; arbitrary initial states are not implemented. Duration is 0.02–120 seconds, a multiple of the existing Cummins 0.02-second step. The downstream RK4 step stays 0.002 seconds. The solver and sensor scheduling are unchanged.

The heading sweep uses the existing `analytic_exponential_oscillators` dataset, whose excitation coefficients are identical for every heading. The demo's heading guard is extended only for this explicit synthetic fixture. Vessel heading and speed remain zero. This is an interface/reproducibility demonstration, NOT evidence of real hull directional response. A general real-hull heading adapter remains future work.

JONSWAP phases use the experiment wave seed. Sensor noise retains the original seeds 101–105. Common seeds therefore pair the wave phases; the experiment is not an ensemble over independently randomized sensors.
