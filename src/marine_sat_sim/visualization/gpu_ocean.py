"""GPU evaluation of the existing VISUAL SEA REPRESENTATION. Presentation only.

The CPU path (OceanSurface.sample + visual_sea_detail) evaluated ~26k vertices x 152
components in Python on every displayed frame (~55 ms). The same closed-form sums now run
in the vertex shader (assets/shaders/ocean_gpu.vert) from a small float texture:

  row 0: recorded JONSWAP components  (amplitude, k = w^2/g, omega, phase)
  row 1: visual detail components     (amplitude, k, omega, phase)
  row 2: visual detail directions     (cos, sin, reach, 0)

``reference_surface`` is a NumPy transliteration of the shader used by tests to prove it
matches visual_sea_detail(OceanSurface.sample(...)). Never a hydrodynamic input.
"""
from __future__ import annotations
import numpy as np

from marine_sat_sim.application.visual_geometry import VISUAL_SEA_DETAIL_SEED, RECORDED_SHARE, recorded_lift

G = 9.80665
DETAIL = 24
# Far field (A2-02): the recorded share is RECORDED_SHARE near the vessel and 1.0 where the seeded
# detail has faded (smoothstep over the longest detail reach, table row 2 column 0). See
# visual_geometry.recorded_lift; the vertex shader `lift` is the same expression.


def wave_table(components, amount=1., seed=VISUAL_SEA_DETAIL_SEED):
    """Return (table[3, width, 4] float32, recorded_count, detail_count, heading)."""
    w = np.asarray(components['omega'], float); a = np.asarray(components['amplitudes'], float)
    p = np.asarray(components['phases'], float); heading = float(components['direction_rad'])
    # Identical draws/order to visual_sea_detail so the GPU sea is the same sea.
    rng = np.random.default_rng(int(seed) % (2**31))
    hs = float(4*np.sqrt(np.sum(a*a)/2)); peak = float(w[np.argmax(a*a)])
    ratios = np.geomspace(.70, 4.8, DETAIL); omega = peak*ratios; k = omega**2/G
    direction = heading + rng.normal(0., .46, DETAIL)
    weights = np.exp(-.5*(np.log(ratios)/.55)**2)/np.sqrt(ratios)
    amplitudes = weights*(hs/4)*np.sqrt(2/np.sum(weights**2))*.92*float(amount)
    phase = rng.uniform(0., 2*np.pi, DETAIL)
    reach = np.maximum(24., 2*np.pi/k*7.)
    width = max(len(w), DETAIL)
    table = np.zeros((3, width, 4), np.float32)
    table[0, :len(w)] = np.c_[a, w*w/G, w, p]
    table[1, :DETAIL] = np.c_[amplitudes, k, omega, phase]
    table[2, :DETAIL] = np.c_[np.cos(direction), np.sin(direction), reach, np.zeros(DETAIL)]
    return table, len(w), DETAIL, heading, hs


def reference_surface(x, z, time_s, table, recorded, detail, heading):
    """NumPy mirror of ocean_gpu.vert (float64). Returns heights and unit normals."""
    x = np.asarray(x, float); z = np.asarray(z, float); t = float(time_s)
    ch, sh = np.cos(heading), np.sin(heading)
    d = x*ch + z*sh
    c = table[0, :recorded].astype(float)
    ph = c[None, :, 3] - d[:, None]*c[None, :, 1] + c[None, :, 2]*t
    h = np.sum(c[None, :, 0]*np.cos(ph), axis=1); s = np.sum(c[None, :, 0]*c[None, :, 1]*np.sin(ph), axis=1)
    r = np.hypot(x, z); rs = np.maximum(r, 1e-9)
    lift, dlift = recorded_lift(r, table[2, 0, 2])
    # Analytic slope of the lifted recorded sea includes the lift derivative (matches visual_sea_detail).
    y = lift*h; dx = lift*s*ch + h*dlift*x/rs; dz = lift*s*sh + h*dlift*z/rs
    for j in range(detail):
        amp, kk, om, phs = table[1, j].astype(float); cx, cz, reach, _ = table[2, j].astype(float)
        q = r/reach; fade = 1./(1.+q**4); der = -4*q**3/reach*fade**2
        psi = kk*(x*cx + z*cz) - om*t + phs
        hh = amp*np.sin(psi); sl = amp*kk*np.cos(psi)
        y += hh*fade; dx += sl*cx*fade + hh*der*x/rs; dz += sl*cz*fade + hh*der*z/rs
    n = np.c_[-dx, np.ones_like(dx), -dz]; n /= np.linalg.norm(n, axis=1)[:, None]
    return y, n


# ---------------------------------------------------------------- multi-scale engineering sea (v2)
# Rows 0-2 are identical to wave_table (recorded swell + seeded directional detail).
# Rows 3-4 add a SHORT wind-sea layer; detail and short layers carry a Gerstner
# horizontal displacement (crest sharpening). All VISUAL ONLY; never a motion input.
#
# Sea-state-derived presentation targets (documented, not tuned by eye):
#   U_eq  = sqrt(Hs / 0.0246)                 Pierson-Moskowitz fully developed equivalent wind
#   W     = 3.84e-6 * U_eq**3.41              Monahan & O'Muircheartaigh (1980) whitecap fraction
#   s2_CM = 0.003 + 5.12e-3 * U_eq            Cox & Munk (1954) total mean-square slope
# Geometry carries GEOMETRY_SLOPE_SHARE of s2_CM; the normal map represents the rest.
SHORT = 20
GEOMETRY_SLOPE_SHARE = .5
SHORT_SEED_OFFSET = 101
FOAM_MIN_WHITECAP = 5e-4      # Monahan fraction below which no crest foam is drawn (A2-07)
STREAK_MIN_WHITECAP = .015    # wind streaks (frag `streakGate`, smoothstep 0.012..0.018) open above this


def sea_targets(hs_m):
    hs = max(float(hs_m), 0.)
    u_eq = float(np.sqrt(hs/0.0246)) if hs > 0 else 0.
    whitecap = 3.84e-6*u_eq**3.41
    slope2 = 0.003 + 5.12e-3*u_eq if hs > 0 else 0.003
    return dict(u_equivalent_m_s=u_eq, whitecap_fraction=float(min(whitecap, .2)), cox_munk_slope2=float(slope2))


def _layer_terms(x, z, t, rows, count, heading=None):
    """Per-point arrays for one directional layer: (amp, k, psi, cosd, sind, fade, q)."""
    amp, k, om, ph = (rows[0][:count, j].astype(float) for j in range(4))
    cx, cz, reach, q = (rows[1][:count, j].astype(float) for j in range(4))
    r = np.hypot(x, z)[:, None]
    fade = 1./(1. + (r/reach[None, :])**4)
    psi = k[None, :]*(x[:, None]*cx[None, :] + z[:, None]*cz[None, :]) - om[None, :]*t + ph[None, :]
    return amp, k, psi, cx, cz, fade, q


def wave_table_v2(components, amount=1., seed=VISUAL_SEA_DETAIL_SEED, calibrate=True):
    """Return dict(table[5, width, 4], counts, chop, foam_threshold, targets, ...)."""
    base, recorded, detail, heading, hs = wave_table(components, amount, seed)
    targets = sea_targets(hs)
    w = np.asarray(components['omega'], float); a = np.asarray(components['amplitudes'], float)
    peak = float(w[np.argmax(a*a)]) if len(w) else 2*np.pi/7.
    lam_p = 2*np.pi*G/peak**2
    rng = np.random.default_rng((int(seed) + SHORT_SEED_OFFSET) % (2**31))
    lam = np.geomspace(16., 1.6, SHORT); k = 2*np.pi/lam; omega = np.sqrt(G*k)
    direction = heading + rng.normal(0., .62, SHORT); phase = rng.uniform(0., 2*np.pi, SHORT)
    reach = np.maximum(14., 9.*lam)
    # Existing detail-layer slope variance, then fill the geometric share of Cox-Munk with the short layer.
    det_amp = base[1, :detail, 0].astype(float); det_k = base[1, :detail, 1].astype(float)
    det_s2 = float(np.sum((det_k*det_amp)**2)/2)
    rec_s2 = float(np.sum((w*w/G*a*RECORDED_SHARE)**2)/2) if len(w) else 0.   # near-vessel share (where foam is drawn)
    share = GEOMETRY_SLOPE_SHARE*(.55 + .45*float(np.clip(hs/4., 0., 1.)))  # calm: most slope is sub-grid
    need = max(share*targets['cox_munk_slope2'] - det_s2 - rec_s2, 0.)
    weight = (lam/lam.min())**-.5                     # shorter waves steeper: long short-waves stay low
    slope = weight*np.sqrt(2*need/np.sum(weight**2))
    short_amp = slope/k*float(amount)
    width = max(base.shape[1], SHORT)
    table = np.zeros((5, width, 4), np.float32)
    table[:3, :base.shape[1]] = base
    table[3, :SHORT] = np.c_[short_amp, k, omega, phase]
    table[4, :SHORT] = np.c_[np.cos(direction), np.sin(direction), reach, np.zeros(SHORT)]
    # Gerstner crest sharpening: one coefficient q for both layers so sum(q*k*a) <= chop.
    steep = float(hs/lam_p) if lam_p > 0 else 0.
    chop = float(np.clip(.20 + .60*np.clip(steep/.026, 0., 1.), .20, .80)) if hs > 0 else 0.
    ka_sum = float(np.sum(det_k*det_amp) + np.sum(k*short_amp))
    q = chop/ka_sum if ka_sum > 0 else 0.
    table[2, :detail, 3] = q; table[4, :SHORT, 3] = q
    result = dict(table=table, recorded=recorded, detail=detail, short=SHORT, heading=heading, hs=hs,
                  chop=chop, q=q, targets=targets, lambda_peak_m=lam_p, steepness=steep,
                  slope2_geometry=det_s2 + rec_s2 + float(np.sum((k*short_amp)**2)/2))
    result['normal_strength'] = float(np.clip(np.sqrt(max(targets['cox_munk_slope2'] - result['slope2_geometry'], 0.))/.18, .15, 1.))
    result['foam_threshold'] = calibrate_foam(result) if calibrate else 0.
    return result


def reference_surface_v2(x, z, time_s, params):
    """NumPy mirror of ocean_gpu.vert v2: (displacement[N,3], normal[N,3], breaking indicator[N]).

    The breaking indicator is the Gerstner Jacobian of the detail layer plus 35 % of the
    short layer (vFoamJ), so ripples alone never produce whitecaps."""
    table = params['table']; x = np.asarray(x, float); z = np.asarray(z, float); t = float(time_s)
    ch, sh = np.cos(params['heading']), np.sin(params['heading'])
    c = table[0, :params['recorded']].astype(float); d = x*ch + z*sh
    ph = c[None, :, 3] - d[:, None]*c[None, :, 1] + c[None, :, 2]*t
    lift, _ = recorded_lift(np.hypot(x, z), table[2, 0, 2])   # shader: no lift-derivative term in the normal
    y = lift*np.sum(c[None, :, 0]*np.cos(ph), axis=1); s = np.sum(c[None, :, 0]*c[None, :, 1]*np.sin(ph), axis=1)
    nx = -lift*s*ch; nz = -lift*s*sh; ny = np.ones_like(x); dx = np.zeros_like(x); dz = np.zeros_like(x); jf = np.ones_like(x)
    for (rows, count), share in ((((table[1], table[2]), params['detail']), 1.), (((table[3], table[4]), params['short']), .35)):
        amp, k, psi, cx, cz, fade, q = _layer_terms(x, z, t, rows, count)
        sn, cs = np.sin(psi), np.cos(psi); wa = amp[None, :]*fade
        y += np.sum(wa*sn, axis=1)
        dx += np.sum(q[None, :]*wa*cs*cx[None, :], axis=1); dz += np.sum(q[None, :]*wa*cs*cz[None, :], axis=1)
        kwa = k[None, :]*wa
        nx -= np.sum(kwa*cs*cx[None, :], axis=1); nz -= np.sum(kwa*cs*cz[None, :], axis=1)
        ny -= np.sum(q[None, :]*kwa*sn, axis=1); jf -= share*np.sum(q[None, :]*kwa*sn, axis=1)
    normal = np.c_[nx, ny, nz]; normal /= np.linalg.norm(normal, axis=1)[:, None]
    params_jf = jf
    return np.c_[dx, y, dz], normal, params_jf


def calibrate_foam(params, samples=64, span=60., times=(0., 2.3, 4.9, 7.4)):
    """Jacobian threshold whose crest area matches the Monahan whitecap fraction.

    Evaluated on the near-vessel patch (|x|,|z| <= span/2, where foam is drawn). Crest
    condition: positive elevation. Returns a threshold J below which foam appears.
    Below FOAM_MIN_WHITECAP (CALM: W = 2e-4, Beaufort 2 shows no whitecaps) no crest foam at all;
    hull contact foam is a separate potential and is not affected."""
    target = params['targets']['whitecap_fraction']
    if target < FOAM_MIN_WHITECAP or params['q'] <= 0:
        return -1.  # no point can satisfy J < -1: no whitecaps
    g = np.linspace(-span/2, span/2, samples); X, Z = np.meshgrid(g, g); x, z = X.ravel(), Z.ravel()
    js = []
    for t in times:
        disp, _, j = reference_surface_v2(x, z, t, params)
        js.append(np.where(disp[:, 1] > 0, j, np.inf))
    js = np.concatenate(js); finite = js[np.isfinite(js)]
    return float(np.quantile(np.r_[finite, np.full(len(js) - len(finite), np.inf)], target))
