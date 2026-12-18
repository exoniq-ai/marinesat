"""Reference comparisons; computing a metric does not grant validation status.

No interpolation, transient removal, phase alignment or normalization is hidden.
NRMSE uses reference peak-to-peak range. PSD is a one-sided boxcar periodogram
with mean removal, density per Hz. Constant-reference R²/NRMSE are undefined.
"""
import numpy as np
from scipy.signal import periodogram

LEVELS = {0:'SYNTHETIC_VERIFICATION',1:'COEFFICIENT_SOURCE_REPRODUCTION',
          2:'REGULAR_WAVE_RAO',3:'S175_EFD',4:'DTMB',5:'ONRT'}


def _vector(value, name, complex_allowed=False):
    if not complex_allowed and np.iscomplexobj(value):raise ValueError(name+': real samples required')
    result=np.asarray(value,dtype=complex if complex_allowed else float)
    if result.ndim!=1 or len(result)<2 or not np.isfinite(result).all():
        raise ValueError(name+': finite vector with at least two samples required')
    return result


def compare_series(time_s, predicted, reference):
    t=_vector(time_s,'time');a=_vector(predicted,'predicted');b=_vector(reference,'reference')
    if not t.shape==a.shape==b.shape:raise ValueError('Aligned sample grids required')
    dt=np.diff(t)
    if np.any(dt<=0) or not np.allclose(dt,dt[0],rtol=1e-8,atol=1e-12):
        raise ValueError('Uniform increasing sample times required; no implicit resampling')
    error=a-b;rmse=float(np.sqrt(np.mean(error**2)))
    scale=float(np.ptp(b));sst=float(np.sum((b-b.mean())**2))
    fa,pa=periodogram(a,fs=1/dt[0],window='boxcar',detrend='constant',scaling='density')
    fb,pb=periodogram(b,fs=1/dt[0],window='boxcar',detrend='constant',scaling='density')
    def peak(f,p):return float(f[np.argmax(p)]) if np.any(p>0) else None
    return dict(rmse=rmse,nrmse_range=rmse/scale if scale>0 else None,
        r_squared=1-float(np.sum(error**2))/sst if sst>0 else None,
        predicted_rms=float(np.sqrt(np.mean(a*a))),reference_rms=float(np.sqrt(np.mean(b*b))),
        predicted_abs_peak=float(np.max(np.abs(a))),reference_abs_peak=float(np.max(np.abs(b))),
        predicted_dominant_frequency_hz=peak(fa,pa),reference_dominant_frequency_hz=peak(fb,pb),
        psd_frequency_hz=fa.tolist(),predicted_psd=pa.tolist(),reference_psd=pb.tolist(),
        psd_scaling='units_squared_per_Hz; boxcar; mean_removed',
        sample_count=len(t),alignment='EXACT_INPUT_GRID_NO_SHIFT',scientific_validation='NOT_ESTABLISHED')


def compare_rao(predicted, reference):
    a=_vector(predicted,'predicted',True);b=_vector(reference,'reference',True)
    if a.shape!=b.shape:raise ValueError('Matching RAO grids required')
    phase=np.angle(a*np.conjugate(b))
    # Phase has no meaning at exactly zero magnitude in either transfer.
    valid=(np.abs(a)>0)&(np.abs(b)>0)
    return dict(magnitude_error=(np.abs(a)-np.abs(b)).tolist(),
        phase_error_rad=[float(p) if keep else None for p,keep in zip(phase,valid)],
        phase_policy='wrapped [-pi,pi]; null at zero amplitude',
        scientific_validation='NOT_ESTABLISHED')


def validation_record(level, metrics=None, evidence=None):
    if level not in LEVELS:raise ValueError('Unknown validation level')
    return dict(level=level,name=LEVELS[level],
        status='NOT_EVALUATED_MISSING_DATA' if metrics is None else 'METRICS_COMPUTED_NOT_ACCEPTED',
        metrics=metrics,evidence=list(evidence or []),
        accepted=False)  # Acceptance requires a separate explicit engineering criterion.
