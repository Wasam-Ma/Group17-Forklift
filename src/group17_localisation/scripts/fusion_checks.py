"""ROS-independent validation for local wheel/IMU docking feedback.

The filter's private ``docking_odom`` frame is deliberately not a TF frame used
for global navigation. These helpers neither estimate pose nor publish messages.
"""

import math


def checked_covariance(cov, size, index, fallback, allow_missing_sentinel=False):
    """Return a validated flattened covariance copy.

    ``size`` is the flattened length (9 for IMU, 36 for Odometry); ``index`` is
    the flattened selected diagonal index (8 for IMU yaw rate, 0 for wheel vx).
    A positive existing variance is retained. Only an entirely zero matrix is
    treated as unspecified and receives the provisional selected variance.

    By default the ROS IMU unavailable-data sentinel (first element -1) raises.
    The explicit allow option returns that sentinel unchanged: it does NOT make
    the associated measurement usable. Angular-velocity consumers must leave
    this option False.
    """
    if isinstance(size, bool) or not isinstance(size, int) or size not in (9, 36):
        raise ValueError('covariance size must be the flattened length 9 or 36')
    dimension = math.isqrt(size)
    if (isinstance(index, bool) or not isinstance(index, int) or
            not 0 <= index < size or index % (dimension + 1)):
        raise ValueError('selected covariance index must be on the diagonal')
    try:
        values = [float(value) for value in cov]
        fallback = float(fallback)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('covariance and fallback must be numeric') from exc
    if len(values) != size or not all(math.isfinite(v) for v in values):
        raise ValueError('covariance must have the expected finite entries')
    if not math.isfinite(fallback) or fallback <= 0:
        raise ValueError('fallback variance must be finite and positive')
    if values[0] == -1.0:
        if allow_missing_sentinel:
            return values
        raise ValueError('measurement marked unavailable by covariance sentinel')
    if all(value == 0.0 for value in values):
        values[index] = fallback
    if any(values[i * (dimension + 1)] < 0.0 for i in range(dimension)):
        raise ValueError('covariance diagonal cannot be negative')
    if values[index] <= 0.0:
        raise ValueError('selected variance missing from a nonzero covariance')

    scale = max(abs(v) for v in values)
    tolerance = 1e-10 * scale
    for i in range(dimension):
        for j in range(i):
            if abs(values[i * dimension + j] - values[j * dimension + i]) > tolerance:
                raise ValueError('covariance must be symmetric')

    # Cholesky with zero pivots validates positive semidefinite matrices, not
    # just positive diagonals. Roundoff-sized residuals are allowed.
    lower = [[0.0] * dimension for _ in range(dimension)]
    for i in range(dimension):
        for j in range(i + 1):
            residual = values[i * dimension + j] - sum(
                lower[i][k] * lower[j][k] for k in range(j))
            if i == j:
                if residual < -tolerance:
                    raise ValueError('covariance must be positive semidefinite')
                lower[i][j] = math.sqrt(max(0.0, residual))
            elif lower[j][j] > 0.0:
                lower[i][j] = residual / lower[j][j]
            elif abs(residual) > tolerance:
                raise ValueError('covariance has an invalid zero-variance correlation')
    return values


class SensorInputGuard:
    """Check individual sensor stamps independently of consumer readiness.

    A consumer FAULT must not cut the EKF's measurement supply. This guard only
    accepts fresh, increasing wheel/IMU stamps; it grants no permission to use
    the EKF output. After a clock regression it rejects that sample and starts
    a new input epoch. The separate FusionGate still requires an explicit
    pipeline restart after a fault.
    """

    def __init__(self, timeout=0.35):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout must be finite and positive')
        self.timeout = float(timeout)
        self._last_stamps = {}
        self._last_ros_ns = None
        self._last_wall = None

    def accept(self, name, stamp_ns, wall, ros_ns):
        if name not in ('wheel', 'imu'):
            raise ValueError('unknown sensor input: ' + str(name))
        if (isinstance(ros_ns, bool) or not isinstance(ros_ns, int) or
                ros_ns <= 0 or not isinstance(wall, (int, float)) or
                isinstance(wall, bool) or not math.isfinite(wall) or wall < 0):
            return False
        regressed = ((self._last_ros_ns is not None and ros_ns < self._last_ros_ns)
                     or (self._last_wall is not None and wall < self._last_wall))
        self._last_ros_ns, self._last_wall = ros_ns, float(wall)
        if regressed:
            self._last_stamps.clear()
            return False
        if (isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int) or
                stamp_ns <= 0 or ros_ns - stamp_ns > self.timeout * 1e9 or
                stamp_ns - ros_ns > FusionGate.FUTURE_TOLERANCE_NS or
                stamp_ns <= self._last_stamps.get(name, 0)):
            return False
        self._last_stamps[name] = stamp_ns
        return True


class FusionGate:
    """Require continuously fresh wheel, IMU and filter messages before use.

    All ROS timestamps are integer nanoseconds; wall time is monotonic seconds.
    ``observe`` returns True only for a newly accepted stamp. Duplicate or
    in-window out-of-order messages do not refresh freshness. An invalid source
    resets pre-readiness warmup; after READY any source fault, source timeout or
    clock regression latches FAULT until this object/node is restarted.
    """

    SOURCES = ('wheel', 'imu', 'filter')
    FUTURE_TOLERANCE_NS = 50_000_000

    def __init__(self, timeout=0.35, warmup=0.5, wall_timeout=None):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout must be finite and positive')
        if not math.isfinite(warmup) or warmup < 0:
            raise ValueError('warmup must be finite and nonnegative')
        self.timeout = float(timeout)
        wall_timeout = timeout if wall_timeout is None else wall_timeout
        if not math.isfinite(wall_timeout) or wall_timeout <= 0:
            raise ValueError('wall_timeout must be finite and positive')
        self.wall_timeout = float(wall_timeout)
        self.warmup = float(warmup)
        self.state = 'WAITING'
        self.reason = 'waiting_for_sources'
        self._samples = {}
        self._last_stamps = {}
        self._warming_since = None
        self._last_ros_ns = None
        self._last_wall = None
        self.first_fault = None

    def _source(self, name):
        if name not in self.SOURCES:
            raise ValueError('unknown fusion source: ' + str(name))

    def _fault_snapshot(self, name, reason):
        """Freeze the last observed timing, before removing a rejected source."""
        sources = {}
        for source in self.SOURCES:
            if source not in self._samples:
                sources[source] = {'seen': False}
                continue
            stamp, received = self._samples[source]
            wall_age = self._last_wall - received
            ros_age = (self._last_ros_ns - stamp) / 1e9
            sources[source] = {
                'seen': True, 'stamp_ns': stamp,
                'wall_age_s': wall_age, 'ros_age_s': ros_age,
                'wall_timeout': wall_age > self.wall_timeout,
                'ros_timeout': ros_age > self.timeout,
                'future_stamp': -ros_age > self.FUTURE_TOLERANCE_NS / 1e9,
            }
        return {
            'source': name, 'reason': str(reason), 'timeout_s': self.timeout,
            'ros_timeout_s': self.timeout, 'wall_timeout_s': self.wall_timeout,
            'last_observed_ros_ns': self._last_ros_ns,
            'last_observed_wall_monotonic_s': self._last_wall,
            'sources': sources,
        }

    def reject(self, name, reason):
        """Invalidate one source; a fault after READY cannot recover silently."""
        self._source(name)
        if self.state == 'FAULT':
            return
        if self.state == 'READY':
            self.first_fault = self._fault_snapshot(name, reason)
        self._samples.pop(name, None)
        self._warming_since = None
        self.reason = str(name) + ': ' + str(reason)
        self.state = 'FAULT' if self.state == 'READY' else 'WAITING'

    def _clock_failure(self, reason):
        if self.state == 'FAULT':
            return False
        was_ready = self.state == 'READY'
        if was_ready:
            self.first_fault = self._fault_snapshot('clock', reason)
        self._samples.clear()
        self._last_stamps.clear()
        self._warming_since = None
        self._last_ros_ns = None
        self._last_wall = None
        self.state = 'FAULT' if was_ready else 'WAITING'
        self.reason = reason
        return False

    def _clock(self, wall, ros_ns):
        if self.state == 'FAULT':
            return False
        if (isinstance(ros_ns, bool) or not isinstance(ros_ns, int) or
                ros_ns <= 0 or not isinstance(wall, (int, float)) or
                isinstance(wall, bool) or not math.isfinite(wall) or wall < 0):
            return self._clock_failure('invalid_or_unstarted_clock')
        if self._last_ros_ns is not None and ros_ns < self._last_ros_ns:
            return self._clock_failure('ros_clock_moved_backwards')
        if self._last_wall is not None and wall < self._last_wall:
            return self._clock_failure('monotonic_clock_moved_backwards')
        self._last_ros_ns = ros_ns
        self._last_wall = float(wall)
        return True

    def _expired(self, wall, ros_ns):
        return [name for name, (stamp, received) in self._samples.items()
                if (wall - received > self.wall_timeout or
                    ros_ns - stamp > self.timeout * 1e9 or
                    stamp - ros_ns > self.FUTURE_TOLERANCE_NS)]

    def _expire_before_update(self, wall, ros_ns):
        expired = self._expired(wall, ros_ns)
        if not expired:
            return True
        if self.state == 'READY':
            self.reject(expired[0], 'source_timeout')
            return False
        for name in expired:
            self._samples.pop(name, None)
        self._warming_since = None
        self.state = 'WAITING'
        self.reason = 'waiting_for_fresh_' + '_'.join(expired)
        return True

    def observe(self, name, stamp_ns, wall, ros_ns):
        self._source(name)
        if not self._clock(wall, ros_ns):
            return False
        if not self._expire_before_update(wall, ros_ns):
            return False
        if (isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int) or
                stamp_ns <= 0):
            self.reject(name, 'invalid_stamp')
            return False
        if (ros_ns - stamp_ns > self.timeout * 1e9 or
                stamp_ns - ros_ns > self.FUTURE_TOLERANCE_NS):
            self.reject(name, 'stale_or_future_stamp')
            if self.first_fault is not None and 'rejected_packet' not in self.first_fault:
                self.first_fault['rejected_packet'] = {'source': name, 'stamp_ns': stamp_ns,
                    'observed_ros_ns': ros_ns, 'age_s': (ros_ns-stamp_ns)/1e9}
            return False
        if stamp_ns <= self._last_stamps.get(name, 0):
            return False
        self._samples[name] = (stamp_ns, float(wall))
        self._last_stamps[name] = stamp_ns
        return True

    def ready(self, wall, ros_ns):
        if not self._clock(wall, ros_ns):
            return False
        if not self._expire_before_update(wall, ros_ns):
            return False
        missing = [name for name in self.SOURCES if name not in self._samples]
        if missing:
            self._warming_since = None
            self.state = 'WAITING'
            self.reason = 'waiting_for_' + '_'.join(missing)
            return False
        if self.state == 'READY':
            return True
        if self._warming_since is None:
            self._warming_since = float(wall)
        if wall - self._warming_since + 1e-12 >= self.warmup:
            self.state = 'READY'
            self.reason = 'fresh_wheel_imu_and_filter'
            return True
        self.state = 'WARMING'
        self.reason = 'warming_up_fresh_sources'
        return False


class ClockArrivalQueue:
    """Hold near-future packets without changing stamps or refreshing health.

    Bounds are transport accommodation, not measurement freshness thresholds.
    Existing FusionGate and SensorInputGuard still check released packets.
    """
    def __init__(self):
        self.items = []

    def offer(self, source, message, stamp, ros, wall):
        lead = (stamp-ros)/1e9
        if ros <= 0 or lead <= 0.05:
            return 'direct'
        if lead > 0.15:
            return 'future_stamp_exceeds_queue_bound'
        if len(self.items) >= 64:
            return 'clock_arrival_queue_overflow'
        self.items.append((source,message,stamp,wall))
        return 'queued'

    def drain(self, ros, wall):
        released, rejected, pending = [], [], []
        for source,message,stamp,received in self.items:
            if wall-received > 0.20:
                rejected.append((source,stamp,'clock_catchup_timeout'))
            elif stamp <= ros:
                released.append((source,message))
            else:
                pending.append((source,message,stamp,received))
        self.items = pending
        return released,rejected
