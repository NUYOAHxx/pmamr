"""Compare executed body motion with independent wheel odometry, in SI units."""
from itertools import pairwise
from math import hypot
from vehicle_core.drive import measured_drive
from vehicle_core.telemetry import percentile
from vehicle_core.course import require


def diagnostics(samples, model):
    # Targets written after step N apply to the following physical interval.
    errors, slip, yaw, lateral, lag = [], [], [], [], []
    peaks = {w.name:0. for w in model.wheels}
    for before,row in pairwise(samples):
        if row['reset'] or before['phase'] not in ('nav','nav_stop','fine','insert','exit','turn','depart','settle'):
            continue
        data = before['physical']
        for wheel,target,rate,angle,got in zip(model.wheels,data['target_rates'],row['wheel_rad_s'],
                                              data['target_angles'],row['steer_rad'],strict=True):
            err = abs(target-rate)
            peaks[wheel.name] = max(peaks[wheel.name],err)
            errors.append(err)
            lag.append(abs(angle-got))
        body = measured_drive(model,row['wheel_rad_s'],row['steer_rad'])
        x,y,w = row['measured_vxyw']
        slip.append(hypot(body.v-x,body.vy-y))
        yaw.append(abs(body.w-w))
        lateral.append(abs(y))
    require(slip,'缺少物理运动反馈')
    return dict(intervals=len(slip), wheel_error_p95_rad_s=percentile(errors), wheel_error_peak_rad_s=peaks,
                steering_error_peak_rad=max(lag), odometry_error_p95_m_s=percentile(slip),
                odometry_error_peak_m_s=max(slip), yaw_rate_error_p95_rad_s=percentile(yaw),
                lateral_peak_m_s=max(lateral))
