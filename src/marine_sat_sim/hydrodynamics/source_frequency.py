"""Frequency-only utilities: no implicit damping, origin shift or added mass."""
import numpy as np

DOFS = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')
# Phase of a complex RAO is undefined at response nodes. These floors are
# declared a priori from that analytic fact, not from observed S175 residuals.
# A sample is phase-eligible iff |source RAO| >= max(ABS_FLOOR, REL_PEAK * peak).
# ABS_FLOOR is 1e-4 in the source SI RAO unit (m/m or rad/m). REL_PEAK is 5% of
# the heading/DOF peak magnitude. Relative complex/magnitude ratios are marked
# not applicable when RMS(|source|) is below ABS_FLOOR.
PHASE_ABS_FLOOR = 1e-4
PHASE_REL_PEAK = 0.05
PHASE_MASK_RULE = (
    'phase_eligible if |source_RAO| >= max(1e-4 SI-RAO-units, 0.05*peak_|source_RAO|); '
    'relative metrics applicable if RMS(|source_RAO|) >= 1e-4; '
    'declared before inspecting S175 residuals; not an acceptance gate'
)


def frequency_response(omega, mass, added_mass, damping, restoring, force, *, viscous=None):
    if not np.isfinite(omega) or omega<=0:raise ValueError('Positive finite frequency required')
    if any(np.iscomplexobj(x) for x in (mass,added_mass,damping,restoring)):
        raise ValueError('Real coefficient matrices required')
    matrices=[np.asarray(x,float) for x in (mass,added_mass,damping,restoring)]
    if any(x.shape!=(6,6) or not np.isfinite(x).all() for x in matrices):raise ValueError('Finite full 6x6 matrices required')
    f=np.asarray(force,complex)
    if f.shape!=(6,) or not np.isfinite(f).all():raise ValueError('Finite 6-DOF force required')
    m,a,b,c=matrices
    if viscous is not None:
        if np.iscomplexobj(viscous):raise ValueError('Real viscous matrix required')
        v=np.asarray(viscous,float)
        if v.shape!=(6,6) or not np.isfinite(v).all():raise ValueError('Invalid explicit viscous matrix')
        b=b+v
    z=c-omega**2*(m+a)+1j*omega*b
    return np.linalg.solve(z,f),float(np.linalg.cond(z))


def source_motion_rao(source, omega, heading):
    """Source-published zero-speed response, complex linear interpolation in band.

    This exposes PATH C reference analysis, NOT an executable vessel trajectory.
    """
    if source.velocities[0]!=0:raise ValueError('Zero-speed source required')
    if not np.isfinite(omega) or not source.frequency[0]<=omega<=source.frequency[-1]:
        raise ValueError('Frequency extrapolation prohibited')
    if not np.isfinite(heading):raise ValueError('Finite heading required')
    h=heading%(2*np.pi);grid=np.r_[source.headings,source.headings[0]+2*np.pi]
    if source.headings[0]!=0:raise ValueError('Explicit zero-heading periodic grid required')
    i=min(np.searchsorted(grid,h,side='right')-1,len(grid)-2)
    fraction=(h-grid[i])/(grid[i+1]-grid[i])
    values=source.motion_amplitude[:,:,:,0]*np.exp(1j*source.motion_phase[:,:,:,0])
    def at(j):
        return np.array([np.interp(omega,source.frequency,v[:,j].real)+1j*np.interp(omega,source.frequency,v[:,j].imag) for v in values])
    return (1-fraction)*at(i)+fraction*at((i+1)%len(source.headings))


def phase_eligibility(reference, *, abs_floor=PHASE_ABS_FLOOR, rel_peak=PHASE_REL_PEAK):
    """Boolean mask for phase statistics; magnitude remains defined at nodes."""
    magnitude = np.abs(np.asarray(reference, complex))
    if magnitude.ndim != 1:
        raise ValueError('Single-DOF complex series required')
    peak = float(np.max(magnitude)) if magnitude.size else 0.0
    threshold = max(float(abs_floor), float(rel_peak)*peak)
    return magnitude >= threshold, threshold


def _rms(values):
    values = np.asarray(values, float)
    return float(np.sqrt(np.mean(np.square(values)))) if values.size else None


def rao_error_metrics(predicted, reference, condition_numbers):
    """Per-DOF complex/magnitude/phase diagnostics. No coefficient tuning."""
    predicted = np.asarray(predicted, complex)
    reference = np.asarray(reference, complex)
    if predicted.shape != reference.shape or predicted.ndim != 2 or predicted.shape[1] != 6:
        raise ValueError('Predicted and reference must be finite (N,6) complex arrays')
    conditions = np.asarray(condition_numbers, float)
    if conditions.shape != (predicted.shape[0],) or not np.isfinite(conditions).all():
        raise ValueError('One finite condition number per frequency required')
    dofs = []
    for index, name in enumerate(DOFS):
        q, ref = predicted[:, index], reference[:, index]
        residual = q - ref
        mag_error = np.abs(q) - np.abs(ref)
        ref_rms = _rms(np.abs(ref))
        complex_rms = _rms(np.abs(residual))
        magnitude_rms = _rms(mag_error)
        relative_ok = ref_rms is not None and ref_rms >= PHASE_ABS_FLOOR
        eligible, threshold = phase_eligibility(ref)
        phase = np.angle(q*np.conjugate(ref))
        phase_samples = phase[eligible]
        dofs.append(dict(
            dof=name,
            complex_rms_error=complex_rms,
            relative_complex_rms_error=(complex_rms/ref_rms) if relative_ok else None,
            magnitude_rms_error=magnitude_rms,
            relative_magnitude_rms_error=(magnitude_rms/ref_rms) if relative_ok else None,
            maximum_magnitude_error=float(np.max(np.abs(mag_error))) if mag_error.size else None,
            maximum_meaningful_magnitude_error=(
                float(np.max(np.abs(mag_error[eligible]))) if np.any(eligible) else None),
            phase_rms_error_rad=_rms(phase_samples),
            maximum_meaningful_phase_error_rad=(
                float(np.max(np.abs(phase_samples))) if phase_samples.size else None),
            phase_eligible_count=int(np.count_nonzero(eligible)),
            phase_sample_count=int(len(ref)),
            phase_threshold=threshold,
            reference_rms=ref_rms,
            relative_metrics_applicable=relative_ok,
            phase_status=('OK' if phase_samples.size else 'PHASE_NOT_APPLICABLE_LOW_AMPLITUDE'),
        ))
    return dict(
        phase_mask_rule=PHASE_MASK_RULE,
        phase_abs_floor=PHASE_ABS_FLOOR,
        phase_rel_peak=PHASE_REL_PEAK,
        condition_number=dict(min=float(np.min(conditions)), max=float(np.max(conditions)),
            mean=float(np.mean(conditions)), median=float(np.median(conditions))),
        dofs=dofs,
    )
