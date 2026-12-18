"""Six mathematical oscillators, NOT coefficients of any vessel or hull.

Analytic passive pair K=D exp(-lambda t), B=D lambda/(lambda²+w²),
A=Ainf-D/(lambda²+w²). Unity low-pass excitation is a test input transfer,
not an empirical JONSWAP-to-hull load model. All six modes spring-restrained.
"""
import numpy as np
from .dataset import HydrodynamicDataset, HydroMetadata, DOFS


def oscillator_fixture(frequency=None):
    w = np.linspace(0, 80, 4001) if frequency is None else np.asarray(frequency)
    mass = np.diag([1., 1., 1., 20., 20., 20.])
    a_inf = .6*mass
    d = .8*mass
    decay = 1.2
    a = a_inf-d/(decay**2+w[:, None, None]**2)
    b = d*decay/(decay**2+w[:, None, None]**2)
    c = mass@np.diag(np.array([.8, .9, 1.1, .75, .9, .6])**2)
    headings = np.arange(4)*np.pi/2
    x = np.broadcast_to((1/(1+1j*.3*w))[None, :, None], (4, len(w), 6)).copy()
    metadata = HydroMetadata(source='synthetic', source_reference='analytic equations in hydrodynamics/fixture.py; not hull data',
        solver_name='analytic_exponential_oscillators', solver_version='1', date='2026-09-11',
        vessel='NONE: six mathematical oscillators', case_name='exponential_memory_six_dof', scale=1.,
        coordinate_frame='forward_starboard_down', dof_order=DOFS, units='SI_m_rad_N_Nm_generalized',
        phase_convention='exp(+iwt)', heading_convention='propagation_toward_clockwise_from_forward',
        frequency_basis='encounter', reference_point_m=(0., 0., 0.), water_density_kg_m3=1025.,
        water_depth_m='infinite', vessel_speed_m_s=0., periodic_headings=True,
        uncertainty={'status': 'not quantified; synthetic fixture has no physical calibration'},
        notes='M=diag(1,1,1,20,20,20); Ainf=.6M; D=.8M; lambda=1.2/s; '
              'C=M diag(.8,.9,1.1,.75,.9,.6)^2; X=1/(1+i*.3*w) in N/m or Nm/m; '
              'heading-independent, spring-restrained, no hull interpretation. Water metadata is scenario context only.')
    return HydrodynamicDataset(w, headings, mass, a, b, x, c, metadata, a_inf)
