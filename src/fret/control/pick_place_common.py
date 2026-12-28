"""Shared pick-and-place simulation types (no ARCO MPC dependency)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
import numpy.typing as npt

from fret.control.pick_place_fsm import PickPlaceState

_OMY_GRASP_PAD_MID_MAX_M = 0.035

_ADHERE_STATES = frozenset(
    {
        PickPlaceState.LIFT,
        PickPlaceState.MOVE_PLACE,
        PickPlaceState.DESCEND_PLACE,
    }
)
_GRASP_ADHERE_AFTER_S = 0.15


def _gripper_near_closed(
    gripper: float,
    *,
    gripper_closed: float,
    gripper_open: float | None,
    closed_tolerance: float,
) -> tuple[bool, float, float]:
    """Return ``(near, dist, thresh)`` using absolute distance to closed.

    OM-X closes toward more negative/smaller values (open=0.019 → closed≈0.006);
    OMY closes toward larger values (open=0 → closed≈1.05). The legacy
    ``gripper >= closed - tol`` test assumed the OMY polarity and kept OM-X
    adhesion stuck on even while fully open.
    """
    dist = abs(float(gripper) - float(gripper_closed))
    if gripper_open is not None:
        span = abs(float(gripper_open) - float(gripper_closed))
        thresh = min(float(closed_tolerance), max(0.35 * span, 1e-4))
    else:
        thresh = float(closed_tolerance)
    return dist <= thresh, dist, thresh


def adhesion_command(
    state: PickPlaceState,
    grasp_hold_t: float,
    *,
    gripper: float | None = None,
    gripper_closed: float = 0.85,
    gripper_open: float | None = None,
    closed_tolerance: float = 0.05,
) -> float:
    """Return adhesion ctrl in ``[0, 1]`` for the current FSM phase."""
    if state == PickPlaceState.GRASP:
        if gripper is not None:
            near, dist, thresh = _gripper_near_closed(
                float(gripper),
                gripper_closed=float(gripper_closed),
                gripper_open=gripper_open,
                closed_tolerance=float(closed_tolerance),
            )
            if near:
                return 1.0
            if float(grasp_hold_t) < _GRASP_ADHERE_AFTER_S:
                return 0.8 if dist <= 1.6 * thresh else 0.0
            return 0.0
        if float(grasp_hold_t) < _GRASP_ADHERE_AFTER_S:
            return 0.0
        return 1.0
    return 1.0 if state in _ADHERE_STATES else 0.0


def pad_midpoint(
    data: Any,
    *,
    pad_right_id: int,
    pad_left_id: int,
) -> npt.NDArray[np.float64]:
    """World-frame midpoint between injected finger pads."""
    return np.asarray(
        0.5
        * (
            np.asarray(data.geom_xpos[pad_right_id], dtype=np.float64)
            + np.asarray(data.geom_xpos[pad_left_id], dtype=np.float64)
        ),
        dtype=np.float64,
    )


def ball_grasp_contact(
    mj: Any,
    model: Any,
    data: Any,
    *,
    box_body_id: int,
    pad_right_id: int,
    pad_left_id: int,
    max_pad_mid_dist_m: float = _OMY_GRASP_PAD_MID_MAX_M,
    allow_pad_mid_fallback: bool = True,
) -> bool:
    """True when the free ball touches a pad (MuJoCo contact or tight midpoint).

    When ``allow_pad_mid_fallback`` is False, only real pad↔ball contacts count
    (honesty gate for OMY / contact-required FSM).
    """
    box_geom_adr = int(model.body_geomadr[box_body_id])
    box_geom_num = int(model.body_geomnum[box_body_id])
    box_geoms = frozenset(range(box_geom_adr, box_geom_adr + box_geom_num))
    pad_contact = False
    for ci in range(int(data.ncon)):
        contact = data.contact[ci]
        g1 = int(contact.geom1)
        g2 = int(contact.geom2)
        if g1 not in box_geoms and g2 not in box_geoms:
            continue
        other = g2 if g1 in box_geoms else g1
        name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, other) or ""
        if name.startswith("pad_"):
            pad_contact = True
            break
    if pad_contact:
        return True
    if not allow_pad_mid_fallback:
        return False
    mid = pad_midpoint(
        data, pad_right_id=pad_right_id, pad_left_id=pad_left_id
    )
    ball = np.asarray(data.xpos[box_body_id], dtype=np.float64)
    return float(np.linalg.norm(ball - mid)) <= float(max_pad_mid_dist_m)


@dataclass(frozen=True)
class PickPlaceSample:
    """One recorded sample of a pick-and-place cycle."""

    q_arm: npt.NDArray[np.float64]
    gripper: float
    box_qpos: npt.NDArray[np.float64]
    state: PickPlaceState
