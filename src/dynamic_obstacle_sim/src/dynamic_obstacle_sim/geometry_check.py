"""Independent ray/box depth comparison for a temporary, known Gazebo calibration cube."""
import numpy as np


OPTICAL_TO_GAZEBO = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def three_face_rotation(center, camera):
    """Face the cube's +++ diagonal at the camera; avoid grazing-angle depth checks."""
    forward = np.asarray(camera, dtype=float)-center
    distance = np.linalg.norm(forward)
    if not np.isfinite(distance) or distance < .6:
        raise ValueError('invalid_calibration_target_distance')
    forward /= distance
    reference = np.eye(3)[np.argmin(abs(forward))]
    side = np.cross(reference, forward); side /= np.linalg.norm(side)
    up = np.cross(forward, side)
    angles = np.arange(3)*2*np.pi/3
    return (forward[:, None]/np.sqrt(3)+np.sqrt(2/3)*
            (side[:, None]*np.cos(angles)+up[:, None]*np.sin(angles)))


def residual_summary(values):
    values = np.asarray(values, dtype=float)
    finite = values[np.isfinite(values)]
    return dict(count=int(values.size), valid_count=int(finite.size),
                mean=float(finite.mean()) if finite.size else None,
                abs_p95=float(np.percentile(abs(finite), 95)) if finite.size else None)


def frame_residuals(observed, origin, directions, center, rotation, half):
    expected, face, valid = box_rays(origin, directions, center, rotation, half)
    delta = np.asarray(observed)-expected
    # Signed normal displacement explains depth amplification; it does not replace the pass gate.
    normal = (np.asarray(directions)@rotation)[np.arange(len(face)), face]
    return ([np.abs(delta[valid & (face == axis)]) for axis in range(3)],
            [(delta*normal)[valid & (face == axis)] for axis in range(3)])


def box_rays(origin, directions, center, rotation, half):
    """Optical rays use z=1: intersection parameter is axial depth, not Euclidean range."""
    o = (np.asarray(origin)-center)@rotation
    d = np.asarray(directions)@rotation
    safe = np.where(np.abs(d) < 1e-12, 1e-12, d)
    a, b = (-half-o)/safe, (half-o)/safe
    near, far = np.minimum(a, b), np.maximum(a, b)
    entry, leave = near.max(1), far.min(1)
    face = near.argmax(1)
    hit = o+entry[:, None]*d
    interior = np.ones(len(d), dtype=bool)
    for axis in range(3):
        interior &= (face == axis) | (np.abs(hit[:, axis]) < half[axis]-.04)
    valid = (entry > .3) & (entry < 4.5) & (leave >= entry) & interior
    return entry, face, valid


def evaluate_geometry(errors, position_errors, angle_errors, frames):
    faces = {}
    for axis in range(3):
        e = np.asarray(errors[axis], dtype=float)
        finite = e[np.isfinite(e)]
        faces[str(axis)] = dict(pixels=int(len(e)), valid_pixels=int(len(finite)),
            p95_m=float(np.percentile(finite, 95)) if len(finite) else None,
            # Invalid depth remains a failure, without comparing NaNs on older NumPy.
            within_8cm_fraction=float(np.sum(finite <= .08)/len(e)) if len(e) else 0.)
    enough = frames >= 20 and all(v['pixels'] >= 100 for v in faces.values())
    depth_ok = enough and all(v['within_8cm_fraction'] >= .95 for v in faces.values())
    body_ok = (len(position_errors) >= 20 and np.isfinite(position_errors).all() and max(position_errors) <= .05
               and len(angle_errors) >= 20 and np.isfinite(angle_errors).all() and max(angle_errors) <= 2.)
    return dict(passed=bool(depth_ok and body_ok), frames=frames, faces=faces,
        body_position_max_m=max(position_errors) if position_errors else None,
        body_rotation_max_deg=max(angle_errors) if angle_errors else None,
        reason=('shadow_geometry_checks_passed' if depth_ok and body_ok else
                'insufficient_three_face_coverage' if not enough else 'geometry_residual_exceeds_threshold'),
        scope='Current-session stationary shadow check, not an execution guarantee or statistical error bound')
