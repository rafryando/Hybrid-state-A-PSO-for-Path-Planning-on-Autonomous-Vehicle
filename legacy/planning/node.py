
import math
from dataclasses import dataclass
from typing import Optional

from .state import VehicleState


@dataclass
class HybridAStarNode:
    """
    Node representation for Hybrid A*.

    The vehicle pose and steering configuration are stored
    together inside VehicleState.

    Attributes
    ----------
    state : VehicleState
        Vehicle pose and four-wheel steering configuration.

    g_cost : float
        Accumulated transition cost from the start node.

    h_cost : float
        Heuristic cost estimate to the goal.

    parent : Optional[HybridAStarNode]
        Previous node in the search tree.

    primitive : object
        Motion primitive used to reach this node.
    """

    state: VehicleState
    g_cost: float = 0.0
    h_cost: float = 0.0
    parent: Optional["HybridAStarNode"] = None
    primitive: object = None

    def __post_init__(self):
        if not isinstance(self.state, VehicleState):
            raise TypeError(
                "state must be an instance of VehicleState."
            )

        if not math.isfinite(self.g_cost):
            raise ValueError("g_cost must be finite.")

        if not math.isfinite(self.h_cost):
            raise ValueError("h_cost must be finite.")

        if self.g_cost < 0.0:
            raise ValueError("g_cost cannot be negative.")

        if self.h_cost < 0.0:
            raise ValueError("h_cost cannot be negative.")

    @property
    def f_cost(self):
        """
        Total estimated cost:

            f(n) = g(n) + h(n)
        """
        return self.g_cost + self.h_cost

    @property
    def steering_angles(self):
        """
        Return the four-wheel steering configuration.

        Returns None if the configuration is unknown.
        """
        return self.state.steering_angles

    @property
    def has_steering_configuration(self):
        """
        Check whether the node has a complete steering configuration.
        """
        return self.state.has_steering_configuration

    def __lt__(self, other):
        """
        Compare nodes by their total estimated cost.

        The heuristic cost is used as a tie-breaker.
        """
        if not isinstance(other, HybridAStarNode):
            return NotImplemented

        if self.f_cost != other.f_cost:
            return self.f_cost < other.f_cost

        return self.h_cost < other.h_cost
