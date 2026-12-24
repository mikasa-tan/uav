"""World-axis-aligned obstacle boxes; aircraft keeps its own body clearance."""
import numpy as np


def signed_distance(relative, size):
    half = np.asarray(size, dtype=float)/2
    if half.shape[-1:] != (3,) or half.ndim not in (1,2) or not np.isfinite(half).all() or np.any(half <= 0):
        raise ValueError('invalid_box_size')
    q = np.abs(np.asarray(relative, dtype=float))-half
    return np.linalg.norm(np.maximum(q, 0), axis=-1)+np.minimum(np.max(q, axis=-1), 0)


def support(normal, size):
    return float(np.abs(normal) @ (np.asarray(size)/2))


def separating_normal(relative, size):
    """Normal of the closest box feature; inside, use the nearest exit face."""
    relative=np.asarray(relative,dtype=float)
    q=np.abs(relative)-np.asarray(size)/2
    normal=np.sign(relative)*np.maximum(q,0)
    norm=np.linalg.norm(normal)
    if norm>1e-9:
        return normal/norm
    axis=int(np.argmax(q)); normal=np.zeros(3)
    normal[axis]=1. if relative[axis]>=0 else -1.
    return normal
