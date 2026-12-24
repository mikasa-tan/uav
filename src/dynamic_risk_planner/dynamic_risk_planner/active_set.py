"""Deterministic geometric active-set screening A(X) subseteq I(X) (Proposal §4.4).

Screening is allowed ONLY for reducing redundant QP rows under fixed radii,
and NEVER removes any (i, s) pair from statistical scoring or final verification.
"""

from typing import Dict, List, Tuple
import numpy as np

from .types import ObstacleHistory, PredictionResult, SceneContext, SpanKey
from .tube_generator import swept_support_upper_bound, total_inflation_margin


def select_active_pairs(
    ctrl: np.ndarray,
    supports: Tuple[Tuple[Tuple[float, float], Tuple[int, ...]], ...],
    prediction: PredictionResult,
    obs_map: Dict[int, ObstacleHistory],
    scene: SceneContext,
    radii: Dict[SpanKey, float],
    normals: Dict[SpanKey, np.ndarray],
    screen_margin: float = 0.75,
) -> List[SpanKey]:
    """Return subset A(X) of pairs whose span hull is within `screen_margin` of the tube.

    Pairs with provable large positive separation margin under the current tube are
    skipped in the QP row build ONLY; continuous_verifier always checks ALL I(X).
    """
    active = []  # type: List[SpanKey]
    for key in prediction.all_keys:
        oid, s_idx = key
        (t0, t1), js = supports[s_idx]
        p0, v0 = prediction.cv_state[oid]
        n = normals[key]
        h = swept_support_upper_bound(p0, v0, t0, t1, n)
        tot = total_inflation_margin(obs_map[oid], scene, radii[key])
        min_proj = float(np.min(ctrl[list(js)] @ n))
        if (min_proj - (h + tot)) <= screen_margin:
            active.append(key)
    return active
