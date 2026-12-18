"""One-way multirate Cummins trajectory -> unchanged v0.2 antenna/controller."""
import numpy as np
from scipy.interpolate import BPoly
from marine_sat_sim.scenarios.moving_base_demo import MovingBaseDemo
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.hydrodynamics.dataset import DOFS


class HydroMotion:
    """C2 quintic Hermite interpolation of displacement, velocity and acceleration.

    Small-angle linear coordinates are interpreted as NED translation and Euler
    pose about heading zero. Exact Euler/body kinematics are then used at the mount.
    This does NOT make the upstream linear hydrodynamics a nonlinear hull model.
    """
    def __init__(self, trajectory):
        self.trajectory = trajectory
        self.polynomial = BPoly.from_derivatives(trajectory.time,
            np.stack([trajectory.displacement, trajectory.velocity, trajectory.acceleration], axis=1),
            extrapolate=False)
        self.first = self.polynomial.derivative()
        self.second = self.polynomial.derivative(2)

    def sample(self, t):
        if not np.isfinite(t) or t < -1e-10 or t > self.trajectory.time[-1]+1e-10:
            raise ValueError('hydro trajectory extrapolation prohibited')
        t = np.clip(t, 0, self.trajectory.time[-1])
        x, xd, xdd = self.polynomial(t), self.first(t), self.second(t)
        phi, theta = x[3:5]; pd, td = xd[3:5]
        if abs(theta) >= np.pi/2-.01:
            raise ValueError('Euler singularity')
        sp, cp, st, ct = np.sin(phi), np.cos(phi), np.sin(theta), np.cos(theta)
        e = np.array([[1, 0, -st], [0, cp, sp*ct], [0, -sp, cp*ct]])
        ed = np.array([[0, 0, -ct*td], [0, -sp*pd, cp*pd*ct-sp*st*td],
                       [0, -cp*pd, -sp*pd*ct-cp*st*td]])
        r = euler_rotation(*x[3:])
        omega = e@xd[3:]
        v = r.T@xd[:3]
        state = np.r_[x, v, omega]
        derivative = np.r_[xd, r.T@xdd[:3]-np.cross(omega, v), ed@xd[3:]+e@xdd[3:]]
        return state, derivative


class HydrodynamicDemo(MovingBaseDemo):
    def __init__(self, dataset, wave, trajectory, dt_s=.002, noise=True, allow_synthetic_heading=False):
        super().__init__(dt_s=dt_s, noise=noise)
        if not np.allclose(dataset.metadata.reference_point_m, 0):
            raise ValueError('demo mount adapter requires reference at body origin; explicit shift required')
        heading_allowed=(allow_synthetic_heading and dataset.metadata.source=='synthetic'
                         and dataset.metadata.solver_name=='analytic_exponential_oscillators')
        if (wave.parameters.direction_rad != 0 and not heading_allowed) or dataset.metadata.vessel_speed_m_s != 0:
            raise ValueError('demo currently requires zero heading/speed; FD interface is more general')
        self.dataset, self.waves = dataset, wave
        self.motion = HydroMotion(trajectory)
        self.initial_state[:12] = self.motion.sample(0)[0]
        self._accepted_time = 0.

    def vessel_rhs(self, t, state):
        return self.motion.sample(t)[1]

    def sample_and_control(self, tick, t, state):
        self._accepted_time = t
        super().sample_and_control(tick, t, state)

    def derivatives(self, t, state):
        stage = state.copy()
        stage[:12], dv = self.motion.sample(t)
        _, solved = self.solve_antenna(t, stage, dv)
        return np.r_[dv, solved['derivative']]

    def project(self, state):
        result = super().project(state)
        result[:12] = self.motion.sample(self._accepted_time+self.dt_s)[0]
        return result

    def observe(self, t, state):
        row = super().observe(t, state)
        tr = self.motion.trajectory
        for j, name in enumerate(DOFS):
            unit = 'm' if j < 3 else 'rad'
            row[f'vessel_{name}_{unit}'] = float(state[j])
            load_unit = 'N' if j < 3 else 'Nm'
            label = 'force' if j < 3 else 'moment'
            row[f'wave_{label}_{name}_{load_unit}'] = float(np.interp(t, tr.time, tr.excitation[:, j]))
            row[f'radiation_{label}_{name}_{load_unit}'] = -float(np.interp(t, tr.time, tr.radiation[:, j]))
            row[f'restoring_{label}_{name}_{load_unit}'] = -float(np.interp(t, tr.time, tr.restoring[:, j]))
        for j, name in enumerate(('u_m_s', 'v_m_s', 'w_m_s', 'p_rad_s', 'q_rad_s', 'r_rad_s')):
            row[f'vessel_{name}'] = float(state[j+6])
        # Irregular sea has many frequencies: these columns explicitly report the peak.
        row['wave_frequency_rad_s'] = 2*np.pi/self.waves.parameters.tp_s
        row['encounter_frequency_rad_s'] = row['wave_frequency_rad_s']
        return row

    def configuration(self):
        config = super().configuration()
        config.pop('vessel'); config.pop('vessel_drag')
        config.update(scenario_name='hydrodynamic_seakeeping_demo', model_version='0.3.0',
            hydrodynamics=self.dataset.summary(), excitation={'model': 'complex component sum, same JONSWAP phases',
                'source': self.dataset.metadata.source}, fidelity_level=3,
            vessel_other_loads='zero; steady wind acts on antenna only; no old synthetic vessel loads used',
            motion_adapter='zero-heading linear NED/Euler Cummins coordinates -> exact body kinematics; C2 quintic Hermite',
            integration='one-way offline multirate: Cummins Newmark .02 s -> antenna RK4 .002 s -> PID/sensors .01 s',
            status='SYNTHETIC / SOFTWARE VERIFICATION; PHYSICAL VALIDATION PENDING')
        return config
