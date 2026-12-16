import random

from dataclasses import dataclass
from typing import Optional, FrozenSet, List

from .probability_model import calculate_inclusion_probability

from ..scenario.vehicle_types import (
    CAV,
    HDV_CONNECTED,
    HDV_UNCONNECTED
)


@dataclass
class VehicleObservation:
    """
    Information available to the traffic-light controller.

    For an unconnected HDV, known_direction must remain None.
    """

    vehicle_id: str
    category: str
    distance_to_stop_line: float
    lane_id: str

    known_direction: Optional[str] = None
    allowed_directions: FrozenSet[str] = frozenset()


@dataclass
class VehicleDecision:
    vehicle_id: str
    category: str
    included: bool
    reason: str

    probability: Optional[float] = None
    random_draw: Optional[float] = None
    n_before: Optional[int] = None


@dataclass
class FormationResult:
    target_direction: str
    platoon_ids: List[str]
    leader_id: Optional[str]
    decisions: List[VehicleDecision]


def form_platoon(
    vehicles,
    target_direction,
    p0=0.8,
    q=0.7,
    seed=42
):
    """
    Form a platoon according to the thesis algorithm.

    Vehicles are processed from the closest to the stop line
    to the farthest.

    The first rejected vehicle terminates platoon formation.
    """

    rng = random.Random(seed)

    # Sort vehicles by distance from the stop line.
    ordered_vehicles = sorted(
        vehicles,
        key=lambda vehicle: vehicle.distance_to_stop_line
    )

    platoon_ids = []
    decisions = []

    # Number of previously accepted ambiguous unconnected HDVs.
    n = 0

    for vehicle in ordered_vehicles:

        included = False
        reason = ""

        probability = None
        random_draw = None
        n_before = None

        # CASE 1: CAV or connected HDV
        if vehicle.category in (CAV, HDV_CONNECTED):

            if vehicle.known_direction is None:
                raise ValueError(
                    f"{vehicle.vehicle_id}: known direction missing"
                )

            if vehicle.known_direction == target_direction:
                included = True
                reason = "known_direction_matches"

            else:
                included = False
                reason = "known_direction_mismatch"

        # CASE 2: unconnected HDV
        elif vehicle.category == HDV_UNCONNECTED:

            if vehicle.known_direction is not None:
                raise ValueError(
                    f"{vehicle.vehicle_id}: "
                    "controller must not know the direction "
                    "of an unconnected HDV"
                )

            allowed = vehicle.allowed_directions

            if not allowed:
                raise ValueError(
                    f"{vehicle.vehicle_id}: "
                    "allowed directions are missing"
                )

            # Target direction is not possible from this lane.
            if target_direction not in allowed:

                included = False
                reason = "target_direction_not_allowed"

            # Only one possible direction: deterministic inclusion.
            elif len(allowed) == 1:

                included = True
                reason = "unique_allowed_direction"

            # Multiple possible directions: probabilistic inclusion.
            else:

                n_before = n

                probability = calculate_inclusion_probability(
                    n=n,
                    p0=p0,
                    q=q
                )

                random_draw = rng.random()

                if random_draw <= probability:

                    included = True
                    reason = "probabilistic_inclusion"

                    # Increment only after successful inclusion.
                    n += 1

                else:

                    included = False
                    reason = "probabilistic_rejection"

        else:
            raise ValueError(
                f"Unknown vehicle category: {vehicle.category}"
            )

        # Store the decision.
        decisions.append(
            VehicleDecision(
                vehicle_id=vehicle.vehicle_id,
                category=vehicle.category,
                included=included,
                reason=reason,
                probability=probability,
                random_draw=random_draw,
                n_before=n_before
            )
        )

        if included:

            platoon_ids.append(vehicle.vehicle_id)

        else:

            # The first excluded vehicle terminates the platoon.
            break

    leader_id = platoon_ids[0] if platoon_ids else None

    return FormationResult(
        target_direction=target_direction,
        platoon_ids=platoon_ids,
        leader_id=leader_id,
        decisions=decisions
    )