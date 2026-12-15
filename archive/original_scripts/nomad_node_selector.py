"""The node search and subgoal rule from official NoMaD navigate.py.

Only the distance scores are supplied by NaviBridger. This does not import
NoMaD's model or make its close_threshold calibrated for NaviBridger.
"""
import math


class NomadNodeSelector:
    def __init__(self, goal_node: int, radius: int = 4, close_threshold: float = 3.):
        if goal_node < 0 or radius < 0 or not math.isfinite(close_threshold):
            raise ValueError('Invalid selector configuration')
        self.goal_node = goal_node
        self.radius = radius
        self.close_threshold = close_threshold
        self.closest_node = 0

    def candidates(self):
        start = max(self.closest_node - self.radius, 0)
        end = min(self.closest_node + self.radius + 1, self.goal_node)
        return list(range(start, end + 1))

    def update(self, distances: dict[int, float]):
        candidates = self.candidates()
        if any(i not in distances or not math.isfinite(distances[i]) for i in candidates):
            raise ValueError('Missing or nonfinite NaviBridger node distance')
        # Official NoMaD navigate.py lines 128-139: the closest node is the
        # argmin, while only the subgoal moves forward by one when close.
        minimum = min(candidates, key=distances.__getitem__)
        advance = int(distances[minimum] < self.close_threshold)
        subgoal = min(minimum + advance, candidates[-1])
        self.closest_node = minimum
        return {'closest_node': minimum, 'subgoal_idx': subgoal,
                'minimum_distance': distances[minimum],
                'advanced_subgoal': bool(advance),
                'candidate_nodes': candidates,
                'reached_goal_official_rule': minimum == self.goal_node}


class MonotonicSubgoalSelector:
    """Optional post-processing of NoMaD's raw subgoal for an ordered route.

    Candidate search and closest-node state remain those of the wrapped
    NoMaD selector. A new instance resets history for each navigation task.
    """

    def __init__(self, goal_node: int, radius: int = 4,
                 close_threshold: float = 3.):
        self.base = NomadNodeSelector(goal_node, radius, close_threshold)
        self.previous_subgoal = None
        self.progress_count = 0
        self.hold_count = 0

    def candidates(self):
        return self.base.candidates()

    def update(self, distances: dict[int, float]):
        raw = self.base.update(distances)
        recommended = raw['subgoal_idx']
        previous = self.previous_subgoal
        current = recommended if previous is None else max(previous, recommended)
        triggered = previous is not None and recommended < previous
        if previous is not None:
            if current > previous:
                self.progress_count += 1
            else:
                self.hold_count += 1
        self.previous_subgoal = current
        return {**raw, 'raw_subgoal': recommended,
                'previous_subgoal': previous,
                'current_subgoal': current,
                'subgoal_idx': current,
                'monotonic_constraint_triggered': triggered,
                'subgoal_progress_count': self.progress_count,
                'subgoal_hold_count': self.hold_count}
