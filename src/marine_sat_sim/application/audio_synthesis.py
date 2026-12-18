"""Deterministic procedural synthesis of the engineering audio bank.

Project-original, generated from code with fixed seeds: no recordings, no third-party
samples, no OEM material. Classification: REPRESENTATIVE PRESENTATION AUDIO. Nothing
here is measured machinery, torque-tool or vessel acoustics, and nothing feeds back
into the scientific model. Re-run ``write_bank`` to reproduce the shipped files bit
for bit (``manifest.json`` stores SHA-256 hashes).
"""
from __future__ import annotations
import hashlib
import json
import wave
from pathlib import Path

import numpy as np
from scipy import signal

RATE = 48000
GENERATOR_VERSION = 1
PEAK_LIMIT = 10**(-1.0/20)   # -1 dBFS ceiling


def _t(seconds):
    return np.arange(int(round(seconds*RATE)))/RATE


def _rng(seed):
    return np.random.default_rng(seed)


def _band(x, lo=None, hi=None, order=4):
    if lo and hi:
        sos = signal.butter(order, [lo, hi], 'bandpass', fs=RATE, output='sos')
    elif lo:
        sos = signal.butter(order, lo, 'highpass', fs=RATE, output='sos')
    else:
        sos = signal.butter(order, hi, 'lowpass', fs=RATE, output='sos')
    return signal.sosfilt(sos, x)


def _circular_band(x, lo=None, hi=None, order=4):
    """Filter a loop as if it repeated forever: no seam transient at the wrap."""
    n = len(x); y = _band(np.concatenate([x, x, x]), lo, hi, order)
    return y[n:2*n]


def _pink(n, seed):
    white = _rng(seed).standard_normal(n)
    f = np.fft.rfftfreq(n, 1/RATE); f[0] = f[1]
    spectrum = np.fft.rfft(white)/np.sqrt(f)
    return np.fft.irfft(spectrum, n)   # circular by construction


def _brown(n, seed):
    white = _rng(seed).standard_normal(n)
    f = np.fft.rfftfreq(n, 1/RATE); f[0] = f[1]
    return np.fft.irfft(np.fft.rfft(white)/f, n)


def _norm_rms(x, rms):
    return x*(rms/max(np.sqrt(np.mean(x**2)), 1e-12))


def _norm_peak(x, peak):
    return x*(peak/max(np.max(np.abs(x)), 1e-12))


def _decay(t, tau, attack=.0015):
    return (1-np.exp(-t/attack))*np.exp(-t/tau)


def _transient(t, at, tau, freqs, noise_band, seed, gains=None):
    """Mechanical impact: filtered noise burst plus damped modal resonances."""
    out = np.zeros_like(t); local = np.clip(t-at, 0, None); on = t >= at
    burst = _band(_rng(seed).standard_normal(len(t)), *noise_band)*_decay(local, tau*.25)*on
    out += .7*burst/max(np.max(np.abs(burst)), 1e-12)
    for k, f in enumerate(freqs):
        g = (gains or [1.]*len(freqs))[k]
        out += g*np.sin(2*np.pi*f*local)*_decay(local, tau*(1-.12*k))*on
    return out


# ------------------------------------------------------------------ loops
def tool_loop(load=False, seconds=1.0, seed=11):
    """Electric screwdriver / torque driver: motor whine + planetary gear mesh."""
    t = _t(seconds); n = len(t)
    mesh = 330 if load else 410          # integer Hz -> seamless over 1 s
    motor = 4*mesh
    wobble = 1+.004*np.sin(2*np.pi*7*t)
    phase_mesh = 2*np.pi*np.cumsum(mesh*wobble)/RATE
    phase_motor = 2*np.pi*np.cumsum(motor*wobble)/RATE
    x = (.55*np.sin(phase_mesh) + .22*np.sin(2*phase_mesh) + .10*np.sin(3*phase_mesh)
         + .28*np.sin(phase_motor) + .08*np.sin(2*phase_motor))
    commutator = np.sign(np.sin(phase_motor*.5))*.05
    x += _circular_band(commutator, 900, 6000, 2)
    hiss = _circular_band(_rng(seed).standard_normal(n), 900, 5200)
    x += _norm_rms(hiss, .06 if not load else .08)
    if load:
        rumble = _circular_band(_rng(seed+1).standard_normal(n), 80, 260, 2)
        x += _norm_rms(rumble, .12)
        x *= 1+.08*np.sin(2*np.pi*12*t)  # clutch/load flutter, integer Hz
    x *= 1+.03*np.sin(2*np.pi*3*t)
    return _norm_rms(x, .16)


def servo_loop(axis='AZ', high=False, seconds=2.0, seed=21):
    """Geared servo axis: low hum, gear mesh, faint PWM whine. Presentation only."""
    t = _t(seconds); n = len(t)
    mesh = (150 if axis == 'AZ' else 205)*(2 if high else 1)
    x = (.45*np.sin(2*np.pi*mesh*t) + .2*np.sin(2*np.pi*2*mesh*t+.3) + .08*np.sin(2*np.pi*3*mesh*t+1.1)
         + .18*np.sin(2*np.pi*100*t) + .06*np.sin(2*np.pi*300*t))
    pwm = (3000 if axis == 'AZ' else 3400) + (400 if high else 0)
    x += (.05 if high else .03)*np.sin(2*np.pi*pwm*t)
    texture = _circular_band(_rng(seed + (1 if high else 0) + (10 if axis == 'EL' else 0)).standard_normal(n), 250, 2400)
    x += _norm_rms(texture, .09 if high else .05)
    x *= 1+.05*np.sin(2*np.pi*(4 if high else 2)*t)
    return _norm_rms(x, .14)


def slide_loop(seconds=2.0, seed=31):
    """Very soft component handling / guide-rail slide."""
    n = len(_t(seconds)); t = _t(seconds)
    x = _circular_band(_brown(n, seed), 60, 420, 2)
    x = _norm_rms(x, .1) + _norm_rms(_circular_band(_pink(n, seed+1), 300, 1400), .035)
    x *= 1+.2*np.sin(2*np.pi*1*t)+.1*np.sin(2*np.pi*3*t+.7)
    return _norm_rms(x, .09)


def water_loop(seconds=8.0, seed=41):
    t = _t(seconds); n = len(t)
    body = _circular_band(_brown(n, seed), 40, 900, 2)
    hiss = _circular_band(_pink(n, seed+1), 400, 3500, 2)
    swell = .55+.25*np.sin(2*np.pi*t/8)+.12*np.sin(2*np.pi*3*t/8+1.3)+.08*np.sin(2*np.pi*5*t/8+.4)
    x = _norm_rms(body, .14)*swell + _norm_rms(hiss, .035)*(swell**2)
    for k, at in enumerate((1.3, 3.9, 6.2)):   # soft hull slaps, periodic positions
        local = np.clip(t-at, 0, None); on = t >= at
        slap = _band(_rng(seed+10+k).standard_normal(n), 120, 1100, 2)*np.exp(-local/.12)*(1-np.exp(-local/.01))*on
        x += _norm_rms(slap, .02)
    return _norm_rms(x, .085)


def wind_loop(seconds=10.0, seed=51):
    t = _t(seconds); n = len(t)
    x = _circular_band(_pink(n, seed), 180, 2600, 2)
    gust = .6+.25*np.sin(2*np.pi*t/10)+.15*np.sin(2*np.pi*3*t/10+.9)
    return _norm_rms(_norm_rms(x, .1)*gust, .1)


def machinery_loop(seconds=4.0, seed=61):
    """Distant auxiliary machinery hum (harmonic series of a 25 Hz firing rate)."""
    t = _t(seconds); n = len(t)
    x = sum(a*np.sin(2*np.pi*f*t+p) for f, a, p in ((50, .5, 0), (75, .3, .4), (100, .35, 1.), (150, .15, .2),
                                                       (200, .08, 2.), (120, .05, 0)))
    x += _norm_rms(_circular_band(_brown(n, seed), 40, 1000, 2), .08)
    x *= 1+.04*np.sin(2*np.pi*.5*t)
    return _norm_rms(x, .12)


# ------------------------------------------------------------------ one-shots
def fastener_click(seed=71):
    t = _t(.16)
    x = _transient(t, .004, .022, (3100, 4700, 6900), (2000, 9000), seed, [1, .6, .35])
    x += .8*_transient(t, .022, .018, (3300, 5100), (2500, 9000), seed+1, [1, .5])
    x += .35*np.sin(2*np.pi*900*np.clip(t-.004, 0, None))*_decay(np.clip(t-.004, 0, None), .01)*(t >= .004)
    return _norm_peak(x, .55)


def fastener_release(seed=81):
    t = _t(.28)
    x = .7*np.sin(2*np.pi*220*t)*_decay(t, .04) + _transient(t, .003, .06, (2600, 4100), (1500, 7000), seed, [.6, .3])
    return _norm_peak(x, .42)


def fastener_insert(seed=91):
    t = _t(.36); n = len(t)
    scrape = _band(_rng(seed).standard_normal(n), 1500, 6000)*(.6+.4*np.sign(np.sin(2*np.pi*45*t)))
    env = np.sin(np.pi*np.clip(t/.36, 0, 1))**1.5
    return _norm_peak(scrape*env + .25*_transient(t, .02, .02, (2200,), (1500, 5000), seed+1), .3)


def connector_unlock(seed=101):
    t = _t(.24); n = len(t)
    x = _transient(t, .01, .015, (1800, 3200), (1200, 6000), seed, [.8, .5])
    x += .9*_transient(t, .1, .016, (1950, 3400), (1200, 6000), seed+1, [.8, .5])
    x += _norm_rms(_band(_rng(seed+2).standard_normal(n), 800, 3000), .03)*np.sin(np.pi*np.clip(t/.12, 0, 1))
    return _norm_peak(x, .4)


def connector_disconnect(seed=111):
    t = _t(.3); n = len(t)
    friction = _band(_rng(seed).standard_normal(n), 700, 3500)*np.exp(-((t-.08)/.05)**2)
    pop = .8*np.sin(2*np.pi*160*np.clip(t-.13, 0, None))*_decay(np.clip(t-.13, 0, None), .05)*(t >= .13)
    pop += .4*np.sin(2*np.pi*700*np.clip(t-.13, 0, None))*_decay(np.clip(t-.13, 0, None), .02)*(t >= .13)
    return _norm_peak(_norm_rms(friction, .05)+pop, .42)


def connector_reconnect(seed=121):
    t = _t(.38); n = len(t)
    slide = _band(_rng(seed).standard_normal(n), 900, 3800)*np.exp(-((t-.07)/.05)**2)
    x = _norm_rms(slide, .05) + _transient(t, .15, .018, (2400, 3900, 5600), (1800, 8000), seed+1, [1, .55, .3])
    x += .7*_transient(t, .19, .02, (2600, 4200), (1800, 8000), seed+2, [.8, .4])
    x += .35*np.sin(2*np.pi*240*np.clip(t-.15, 0, None))*_decay(np.clip(t-.15, 0, None), .04)*(t >= .15)
    return _norm_peak(x, .48)


def component_seat(seed=131):
    t = _t(.7)
    f = 105*np.exp(-t/.25)+65
    thud = np.sin(2*np.pi*np.cumsum(f)/RATE)*_decay(t, .12, .003)
    x = .9*thud + .35*np.sin(2*np.pi*480*t)*_decay(t, .035) + .12*np.sin(2*np.pi*1900*t)*_decay(t, .2)
    x += .2*_transient(t, .0, .03, (1200,), (300, 3000), seed)
    return _norm_peak(x, .6)


def _chime(t, start, f, tau=.28):
    local = np.clip(t-start, 0, None); on = t >= start
    env = (1-np.exp(-local/.006))*np.exp(-local/tau)*on
    return env*(np.sin(2*np.pi*f*local) + .18*np.sin(2*np.pi*2*f*local) + .05*np.sin(2*np.pi*2.76*f*local))


def lock_confirm():
    t = _t(.75)
    return _norm_peak(_chime(t, 0., 1046.5) + .85*_chime(t, .11, 1568.0), .28)


def lock_lost():
    t = _t(.8)
    return _norm_peak(_chime(t, 0., 784.0, .3) + .9*_chime(t, .16, 587.3, .34), .26)


BANK = {
    # name: (function, category, loop, description)
    'fastener_tool_run': (lambda: tool_loop(False), 'MECHANICAL', True, 'driver run-out/run-in, free speed'),
    'fastener_tool_torque': (lambda: tool_loop(True), 'MECHANICAL', True, 'driver under load (breakaway / tightening)'),
    'fastener_click': (fastener_click, 'MECHANICAL', False, 'final clutch click when a fastener seats'),
    'fastener_release': (fastener_release, 'MECHANICAL', False, 'fastener breakaway release'),
    'fastener_insert': (fastener_insert, 'MECHANICAL', False, 'thread engagement on insertion'),
    'connector_unlock': (connector_unlock, 'MECHANICAL', False, 'bayonet coupling nut unlock detents'),
    'connector_disconnect': (connector_disconnect, 'MECHANICAL', False, 'plug withdrawal'),
    'connector_reconnect': (connector_reconnect, 'MECHANICAL', False, 'plug insertion and latch'),
    'component_slide': (slide_loop, 'MECHANICAL', True, 'soft handling while a component moves'),
    'component_seat': (component_seat, 'MECHANICAL', False, 'component seating on its mount interface'),
    'servo_az_low': (lambda: servo_loop('AZ', False), 'MECHANICAL', True, 'AZ axis drive, low speed'),
    'servo_az_high': (lambda: servo_loop('AZ', True), 'MECHANICAL', True, 'AZ axis drive, high speed'),
    'servo_el_low': (lambda: servo_loop('EL', False), 'MECHANICAL', True, 'EL axis drive, low speed'),
    'servo_el_high': (lambda: servo_loop('EL', True), 'MECHANICAL', True, 'EL axis drive, high speed'),
    'ambience_water': (water_loop, 'ENVIRONMENT', True, 'representative water/hull ambience'),
    'ambience_wind': (wind_loop, 'ENVIRONMENT', True, 'representative wind/sea ambience'),
    'ambience_machinery': (machinery_loop, 'ENVIRONMENT', True, 'representative distant machinery hum'),
    'lock_confirm': (lock_confirm, 'NOTIFICATION', False, 'GEOMETRIC POINTING LOCK entered'),
    'lock_lost': (lock_lost, 'NOTIFICATION', False, 'GEOMETRIC POINTING LOCK lost'),
}


def _pcm(x):
    x = np.clip(x, -PEAK_LIMIT, PEAK_LIMIT)
    return (np.round(x*32767)).astype('<i2').tobytes()


def write_bank(folder):
    folder = Path(folder); folder.mkdir(parents=True, exist_ok=True)
    manifest = dict(classification='REPRESENTATIVE PRESENTATION AUDIO · PROCEDURALLY GENERATED · NOT MEASURED ACOUSTICS',
                    provenance='Project-original. Generated deterministically by marine_sat_sim.application.audio_synthesis '
                               f'(generator v{GENERATOR_VERSION}, numpy/scipy, fixed seeds). No recordings, downloads, '
                               'third-party samples or OEM material. Owned by the project; no external licence obligations.',
                    sample_rate=RATE, channels=1, bits=16, files={})
    for name, (fn, category, loop, description) in BANK.items():
        x = fn()
        if not loop:  # click-free edges: 1 ms fade-in, 12 ms fade-out
            n_in, n_out = int(.001*RATE), int(.012*RATE)
            x = x.copy(); x[:n_in] *= np.linspace(0, 1, n_in); x[-n_out:] *= np.linspace(1, 0, n_out)**2
        data = _pcm(x)
        path = folder/f'{name}.wav'
        with wave.open(str(path), 'wb') as handle:
            handle.setnchannels(1); handle.setsampwidth(2); handle.setframerate(RATE); handle.writeframes(data)
        manifest['files'][name] = dict(file=path.name, category=category, loop=loop, description=description,
                                       seconds=round(len(x)/RATE, 4), sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    (folder/'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    return manifest
