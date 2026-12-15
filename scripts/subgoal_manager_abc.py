"""A/B/C management after the existing NoMaD-style visual distance scores."""
from math import isfinite


class SubgoalManager:
    def __init__(self, goal_node, mode, radius=4, close_threshold=3,
                 reach_confirm_frames=3, lost_confirm_frames=3,
                 backward_tolerance=3, lost_distance_threshold=5.,
                 recovery_radius=8, recovery_timeout_frames=10):
        if mode not in ('nomad_original', 'soft_monotonic', 'soft_monotonic_recovery'):
            raise ValueError(mode)
        self.goal_node = goal_node
        self.mode = mode
        self.radius = radius
        self.close_threshold = close_threshold
        self.reach_confirm_frames = reach_confirm_frames
        self.lost_confirm_frames = lost_confirm_frames
        self.backward_tolerance = backward_tolerance
        self.lost_distance_threshold = lost_distance_threshold
        self.recovery_radius = recovery_radius
        self.recovery_timeout_frames = recovery_timeout_frames
        self.closest_node = 0
        self.current_subgoal = None
        self.pending_subgoal = None
        self.advance_count = 0
        self.distance_bad_count = 0
        self.backward_bad_count = 0
        self.state = 'TRACKING'
        self.recovery_frames = 0
        self.recovery_matches = []
        self.progress_count = 0
        self.hold_count = 0

    def candidates(self):
        if self.state == 'RELOCALIZATION' and self.recovery_frames >= 1:
            return list(range(self.goal_node + 1))
        radius = self.recovery_radius if self.state == 'RELOCALIZATION' else self.radius
        start = max(self.closest_node-radius, 0)
        end = min(self.closest_node+radius+1, self.goal_node)
        return list(range(start, end+1))

    def update(self, distances):
        candidates = self.candidates()
        if any(i not in distances or not isfinite(distances[i]) for i in candidates):
            raise ValueError('Missing or nonfinite node distance')
        closest = min(candidates, key=distances.__getitem__)
        minimum = float(distances[closest])
        # Official NoMaD local-window clamp, shared by all modes.
        raw = min(closest + int(minimum < self.close_threshold), candidates[-1])
        previous = self.current_subgoal
        events = []
        triggered = False
        success = False
        recovery_candidate = None
        recovery_distance = None
        if self.state == 'RELOCALIZATION':
            self.recovery_frames += 1
            recovery_candidate, recovery_distance = closest, minimum
            if minimum <= self.close_threshold:
                self.recovery_matches.append(closest)
                self.recovery_matches = self.recovery_matches[-self.lost_confirm_frames:]
            else:
                self.recovery_matches.clear()
            if (len(self.recovery_matches) >= self.lost_confirm_frames
                    and max(self.recovery_matches)-min(self.recovery_matches) <= 1):
                self.closest_node = closest
                self.current_subgoal = raw
                self.state = 'TRACKING'
                self.advance_count = 0
                self.pending_subgoal = None
                self.distance_bad_count = 0
                self.backward_bad_count = 0
                success = True
                events.append('relocalization_success')
            elif self.recovery_frames >= self.recovery_timeout_frames:
                self.state = 'LOST'
                events.append('relocalization_failed_lost')
            else:
                events.append('relocalization_search')
        elif self.state == 'TRACKING':
            self.closest_node = closest
            if previous is None or self.mode == 'nomad_original':
                self.current_subgoal = raw
            elif raw > previous:
                self.pending_subgoal = max(self.pending_subgoal or raw, raw)
                self.advance_count += 1
                if self.advance_count >= self.reach_confirm_frames:
                    self.current_subgoal = max(previous, self.pending_subgoal)
                    self.advance_count = 0
                    self.pending_subgoal = None
            else:
                self.advance_count = 0
                self.pending_subgoal = None
            if self.mode == 'soft_monotonic_recovery' and previous is not None:
                self.distance_bad_count = self.distance_bad_count+1 if minimum > self.lost_distance_threshold else 0
                self.backward_bad_count = self.backward_bad_count+1 if closest <= self.current_subgoal-self.backward_tolerance else 0
                if (self.distance_bad_count >= self.lost_confirm_frames
                        or self.backward_bad_count >= self.lost_confirm_frames):
                    self.current_subgoal = previous
                    self.advance_count = 0
                    self.pending_subgoal = None
                    self.state = 'RELOCALIZATION'
                    self.recovery_frames = 0
                    self.recovery_matches.clear()
                    triggered = True
                    events.append('relocalization_triggered')
        if previous is not None:
            if self.current_subgoal == previous:
                self.hold_count += 1
            else:
                self.progress_count += int(self.current_subgoal > previous)
        if previous is not None and self.current_subgoal != previous:
            events.append('subgoal_updated')
        return {
            'planner_mode': self.mode, 'navigation_state': self.state,
            'candidate_nodes': candidates, 'candidate_start': candidates[0],
            'candidate_end': candidates[-1], 'candidate_count': len(candidates),
            'closest_node': closest, 'min_distance': minimum,
            'minimum_distance': minimum, 'subgoal_idx': self.current_subgoal,
            'reached_goal_official_rule': closest == self.goal_node and self.state == 'TRACKING',
            'raw_subgoal': raw, 'previous_subgoal': previous,
            'current_subgoal': self.current_subgoal,
            'pending_subgoal': self.pending_subgoal, 'advance_count': self.advance_count,
            'distance_bad_count': self.distance_bad_count,
            'backward_bad_count': self.backward_bad_count,
            'relocalization_triggered': triggered,
            'relocalization_radius': self.recovery_radius if self.state == 'RELOCALIZATION' else None,
            'relocalization_candidate': recovery_candidate,
            'relocalization_distance': recovery_distance,
            'relocalization_success': success,
            'hold_count': self.hold_count,
            'progress_count': self.progress_count,
            'subgoal_updated': previous is not None and self.current_subgoal != previous,
            'events': events,
        }
