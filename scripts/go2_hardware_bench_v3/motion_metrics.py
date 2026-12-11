"""Trace-only leg-target smoothness and sampled motion vibration diagnostics.

No filtering or interpolation is applied. Finite differences and periodograms
never cross phase, command, warmup, first-unsafe, or nonfinite boundaries.
"""
import numpy as np

BANDS = ((.1, 1.), (1., 5.), (5., 10.), (10., 20.))
SPEED_BINS = ((0., .1), (.1, .3), (.3, .6), (.6, None))


def _runs(mask):
    edges = np.diff(np.r_[False, mask, False].astype(np.int8))
    return zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1))


def _segments(t, steady):
    """Constant-command, same-phase valid pieces, with environment index."""
    command = np.asarray(t['command'], dtype=float)[..., :3]
    phase = np.asarray(t['phase'])
    velocity = np.asarray(t['velocity'], dtype=float)
    finite = np.isfinite(command).all(-1) & np.isfinite(velocity[..., :2]).all(-1) & np.isfinite(phase)
    parts = []
    for env in range(steady.shape[1]):
        for start, end in _runs(steady[:, env] & finite[:, env]):
            cuts = np.flatnonzero((phase[start+1:end, env] != phase[start:end-1, env]) |
                np.any(command[start+1:end, env] != command[start:end-1, env], axis=-1)) + start + 1
            for a, b in zip(np.r_[start, cuts], np.r_[cuts, end]):
                speed = np.linalg.norm(velocity[a:b, env, :2], axis=-1)
                stand = bool(np.all(np.abs(command[a, env]) < 1e-6))
                parts.append((env, int(a), int(b), stand, float(speed.mean())))
    return parts


def _pieces(signal, segments):
    """Split again at channel nonfinites; do not bridge missing sensor ticks."""
    if signal is None:
        return []
    result = []
    for env, a, b, *_ in segments:
        values = signal[a:b, env]
        for lo, hi in _runs(np.isfinite(values).all(-1)):
            result.append((env, values[lo:hi]))
    return result


def _stats(pieces, dt, units, demean=False):
    count = sum(len(x) for _, x in pieces)
    sums = [np.sum((x-x.mean(axis=0) if demean else x)**2, axis=0) for _, x in pieces]
    power = np.sum(sums, axis=0)/count if count else None
    return dict(rms=float(np.sqrt(np.mean(power))) if count else None,
                per_channel_rms=np.sqrt(power).tolist() if count else None,
                samples=count, seconds=count*dt, env_count=len({env for env, _ in pieces}), units=units)


def _difference(pieces, order, dt):
    return [(env, np.diff(x, n=order, axis=0)/dt**order) for env, x in pieces if len(x) > order]


def _bands(pieces, dt, units):
    out = []
    nyquist = .5/dt
    for low, high in BANDS:
        count, segments, powers, envs = 0, 0, [], set()
        if high <= nyquist + 1e-10:
            for env, x in pieces:
                n = len(x)
                # Two cycles of the lowest band frequency and at least 2 s.
                # Require frequency resolution no coarser than half the band.
                if n*dt + 1e-10 < max(2., 2./low):
                    continue
                hz = np.fft.rfftfreq(n, dt)
                if 1/(n*dt) > (high-low)/2:
                    continue
                bins = (hz >= low) & (hz < high)
                if not bins.any():
                    continue
                window = np.hanning(n)
                centered = x-x.mean(axis=0)
                spectrum = np.abs(np.fft.rfft(centered*window[:, None], axis=0))**2
                weights = np.full(len(hz), 2.)
                weights[0] = 1.
                if n % 2 == 0:
                    weights[-1] = 1.
                # One-sided periodogram integrated over discrete Fourier bins.
                power = (spectrum*weights[:, None]/(n*np.sum(window**2)))[bins].sum(axis=0)
                powers.append(power*n)
                count += n
                segments += 1
                envs.add(env)
        total = np.sum(powers, axis=0)/count if count else None
        out.append(dict(range_hz=[low, high], power=float(np.mean(total)) if count else None,
            per_channel_power=total.tolist() if count else None,
            rms=float(np.sqrt(np.mean(total))) if count else None,
            samples=count, seconds=count*dt, segments=segments, env_count=len(envs), units=f'({units})^2'))
    return out


def _motion(signal, segments, dt, units, order=0, ac=False):
    pieces = _pieces(signal, segments)
    if order:
        pieces = _difference(pieces, order, dt)
    value = _stats(pieces, dt, units, demean=ac)
    value['bands'] = _bands(pieces, dt, units)
    return value


def _channel(t, key, width=None):
    if key not in t:
        return None
    signal = np.asarray(t[key], dtype=np.float64)
    if signal.ndim != 3:
        raise ValueError(f'{key}: expected ticks x environments x channels')
    if width is not None:
        if signal.shape[-1] < width:
            raise ValueError(f'{key}: requires at least {width} channels')
        signal = signal[..., :width]
    return signal


def _group(t, segments, dt, name, context, speed_bin):
    n = np.asarray(t['unsafe']).shape[1]
    counts = np.zeros(n, dtype=int)
    speed_sum = command_sum = yaw_sum = 0.
    velocity = np.asarray(t['velocity'], dtype=float)
    command = np.asarray(t['command'], dtype=float)
    for env, a, b, *_ in segments:
        counts[env] += b-a
        speed_sum += np.linalg.norm(velocity[a:b, env, :2], axis=-1).sum()
        command_sum += np.linalg.norm(command[a:b, env, :2], axis=-1).sum()
        yaw_sum += np.abs(command[a:b, env, 2]).sum()
    count = int(counts.sum())
    targets = _pieces(_channel(t, 'target', 12), segments)
    torques = _pieces(_channel(t, 'torque', 12), segments)
    pos = _channel(t, 'pos', 3)
    vertical = pos[..., 2:3] if pos is not None else None
    out = dict(group_id=name, context=context, speed_bin_m_s=speed_bin,
        exposure=dict(samples=count, surviving_env_seconds=count*dt, per_env_seconds=(counts*dt).tolist()),
        achieved_speed_mean_m_s=float(speed_sum/count) if count else None,
        commanded_speed_mean_m_s=float(command_sum/count) if count else None,
        commanded_yaw_abs_mean_rad_s=float(yaw_sum/count) if count else None,
        target_velocity=_stats(_difference(targets, 1, dt), dt, 'rad/s'),
        target_acceleration=_stats(_difference(targets, 2, dt), dt, 'rad/s^2'),
        torque_rate=_stats(_difference(torques, 1, dt), dt, 'Nm/s'),
        joint_velocity=_motion(_channel(t, 'joint_velocity', 12), segments, dt, 'rad/s'),
        base_ang_velocity=_motion(_channel(t, 'base_ang_velocity', 3), segments, dt, 'rad/s'),
        vertical_position=_motion(vertical, segments, dt, 'm', ac=True),
        vertical_velocity=_motion(vertical, segments, dt, 'm/s', order=1),
        vertical_acceleration=_motion(vertical, segments, dt, 'm/s^2', order=2))
    return out


def compute(t, scenario):
    """Return physical-unit RMS diagnostics, spectra, context and exposure.

    Speed bins classify whole steady constant-command pieces by achieved mean
    planar speed. A nonzero command that produces no motion remains a moving
    context in the lowest achieved-speed bin, never a standing success.
    """
    dt = float(t['dt'])
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError('smoothness requires positive finite dt')
    unsafe = np.asarray(t['unsafe'], dtype=bool)
    valid = np.cumsum(unsafe, axis=0) == 0
    steady = valid & (np.asarray(t['phase_age']) >= scenario.steady_after_s)
    segments = _segments(t, steady)
    stand = [x for x in segments if x[3]]
    moving = [x for x in segments if not x[3]]
    groups = [_group(t, stand, dt, 'stand', 'stand', None),
              _group(t, moving, dt, 'moving', 'moving', None)]
    ids = ('moving_0_0.1', 'moving_0.1_0.3', 'moving_0.3_0.6', 'moving_0.6_plus')
    for name, (low, high) in zip(ids, SPEED_BINS):
        selected = [x for x in moving if x[4] >= low and (high is None or x[4] < high)]
        groups.append(_group(t, selected, dt, name, 'moving', [low, high]))
    return dict(version=1, sampling_hz=1/dt, nyquist_hz=.5/dt,
        bands_hz=[list(x) for x in BANDS],
        method=dict(joints='first 12 leg joints; targets include action scale and offsets',
            derivatives='float64 forward finite differences; only contiguous steady finite same-phase/command pieces',
            spectra='demeaned Hann one-sided periodogram, normalized by window power, integrated Fourier bins; sample-weighted pieces',
            spectrum_min_duration='max(2 s, 2 / lower band edge); resolution <= half band width',
            band_intervals='lower inclusive, upper exclusive; full band must fit Nyquist',
            vertical='world base position z; AC RMS demeaned per piece; velocity/acceleration by finite differences',
            torque='sampled policy-tick torque; does not measure unresolved physics-substep torque changes',
            speed_bins='whole steady constant-command pieces by achieved mean planar speed; nonzero yaw-only commands are moving',
            boundary='sampled diagnostics only; no attribution of normal gait or vibration; no frequencies above Nyquist'),
        groups=groups)
