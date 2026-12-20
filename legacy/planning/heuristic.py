
import math


class HybridAStarHeuristic:
    """
    Heuristic functions for Hybrid A*.
    """

    @staticmethod
    def euclidean_distance(state, goal):
        """
        Calculate Euclidean distance between current
        state and goal position.
        """

        dx = goal.x - state.x
        dy = goal.y - state.y

        return math.hypot(dx, dy)
