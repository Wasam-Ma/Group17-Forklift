"""Image-derived upright pallet pose. No map, world pose or target yaw input.

The mission's pallet marker is vertical, with marker +Y upwards. Fitting four
unknowns (XYZ, yaw) removes spurious pitch/roll from the steering estimate.
Requires a flat, approximately level base/pallet; rejects a poor pixel fit.
"""
import math
import numpy as np


class HeadingPrior:
    """A measured stationary marker direction, with finite propagation bounds."""
    def __init__(self):
        self.anchor=None

    def observe(self, heading_in_odom, base_in_odom, stamp):
        if all(math.isfinite(v) for v in (heading_in_odom,*base_in_odom,stamp)):
            self.anchor=(heading_in_odom,tuple(base_in_odom),stamp)

    def at(self, base_in_odom, stamp):
        if self.anchor is None:return None
        heading,base,then=self.anchor
        if not all(math.isfinite(v) for v in (*base_in_odom,stamp)):return None
        turn=math.atan2(math.sin(base_in_odom[2]-base[2]),math.cos(base_in_odom[2]-base[2]))
        if (not 0<=stamp-then<=8. or math.hypot(base_in_odom[0]-base[0],base_in_odom[1]-base[1])>.20
                or abs(turn)>.35):return None
        return math.atan2(math.sin(heading-base_in_odom[2]),math.cos(heading-base_in_odom[2]))


def upright_rotation(yaw):
    s, c = math.sin(yaw), math.cos(yaw)
    return np.array([[s, 0., -c], [-c, 0., -s], [0., 1., 0.]])


def project_upright(state, points, camera_to_base_r, camera_to_base_t, k, d):
    base = points @ upright_rotation(float(state[3])).T + state[:3]
    camera = (base-camera_to_base_t) @ camera_to_base_r
    if np.any(camera[:, 2] <= .02):
        raise ValueError('upright_pose_behind_camera')
    x, y = camera[:, 0]/camera[:, 2], camera[:, 1]/camera[:, 2]
    coefficients = np.zeros(8)
    if len(d) not in (0, 4, 5, 8):
        raise ValueError('unsupported_camera_distortion')
    coefficients[:len(d)] = d
    k1, k2, p1, p2, k3, k4, k5, k6 = coefficients
    rr = x*x+y*y
    radial = (1+k1*rr+k2*rr**2+k3*rr**3)/(1+k4*rr+k5*rr**2+k6*rr**3)
    xd = x*radial + 2*p1*x*y + p2*(rr+2*x*x)
    yd = y*radial + p1*(rr+2*y*y) + 2*p2*x*y
    return np.column_stack((k[0, 0]*xd+k[0, 1]*yd+k[0, 2], k[1, 1]*yd+k[1, 2]))


def fit_upright(corners, size, k, d, camera_to_base_r, camera_to_base_t, seeds,
                yaw_prior=None, return_details=False):
    corners, k, d = np.asarray(corners), np.asarray(k), np.asarray(d)
    rotation, translation = np.asarray(camera_to_base_r), np.asarray(camera_to_base_t)
    h = size/2
    points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])

    def project(p):
        return project_upright(p, points, rotation, translation, k, d)

    def optimise(project_fn, initial):
        state=np.asarray(initial,dtype=float).copy()
        damping=.001
        eye=np.eye(len(state))
        for _ in range(35):
            residual=(project_fn(state)-corners).ravel()
            jac=np.column_stack([
                ((project_fn(state+eye[i]*1e-5)-project_fn(state-eye[i]*1e-5))/2e-5).ravel()
                for i in range(len(state))])
            normal=jac.T@jac
            step=np.linalg.solve(normal+damping*np.diag(np.maximum(np.diag(normal),1)), -jac.T@residual)
            trial=state+step
            if np.linalg.norm(project_fn(trial)-corners) < np.linalg.norm(residual):
                state=trial;damping=max(1e-8,damping/3)
                if np.linalg.norm(step)<1e-8:break
            else:damping*=8
        error=float(np.sqrt(np.mean(np.sum((project_fn(state)-corners)**2,axis=1))))
        return state,error

    solutions = []
    for seed in seeds:
        try:
            state,error=optimise(project,seed)
            state[3] = math.atan2(math.sin(state[3]), math.cos(state[3]))
            if np.isfinite(state).all() and abs(state[3]) < math.pi/2:
                solutions.append((error, state))
        except (ValueError, np.linalg.LinAlgError, FloatingPointError):
            continue
    if not solutions:
        raise ValueError('upright_pose_fit_failed')
    solutions.sort(key=lambda x: x[0])
    error, state = solutions[0]
    if error > .35:
        raise ValueError('upright_marker_pixel_fit_rejected')
    plausible=[s for e,s in solutions if e<=error+.03]
    ambiguous=any(abs(math.atan2(math.sin(other[3]-state[3]), math.cos(other[3]-state[3])))>.04
                  for other in plausible)
    details={'heading_source':'image','unconstrained_error_px':error,
             'candidate_yaws_rad':[float(s[3]) for s in plausible]}
    if ambiguous:
        if yaw_prior is None or not math.isfinite(yaw_prior):
            raise ValueError('upright_marker_heading_ambiguous')
        prior=math.atan2(math.sin(yaw_prior),math.cos(yaw_prior))
        # The prior must lie inside the image-supported ambiguity interval.
        # It is a previously measured direction propagated by odometry, never
        # a hard-coded world yaw. The caller separately bounds its age/travel.
        yaws=[float(s[3]) for s in plausible]
        if not min(yaws)-.02<=prior<=max(yaws)+.02:
            raise ValueError('marker_heading_prior_inconsistent')
        def fixed_heading(xyz):return project(np.r_[xyz,prior])
        try:
            position,prior_error=optimise(fixed_heading,state[:3])
        except (ValueError,np.linalg.LinAlgError,FloatingPointError):
            raise ValueError('marker_heading_prior_fit_failed')
        # At ~50 pixels, opposite edges can differ by one raster pixel. Allow
        # subpixel residuals, not an arbitrary relaxation of the camera pose.
        if not np.isfinite(position).all() or prior_error>.50 or prior_error>error+.35:
            raise ValueError('marker_heading_prior_pixel_fit_rejected')
        state=np.r_[position,prior];error=prior_error
        details['heading_source']='bounded_odometry_prior'
    result=(state,error,details) if return_details else (state,error)
    return result
