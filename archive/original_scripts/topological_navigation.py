"""Image-node route planning and bounded subgoal switching for NaviBridger.

The topology is recorded from a traversed route. Simulator pose is used
only for building/evaluating the map; online localization uses image distances.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from pathlib import Path


@dataclass(frozen=True)
class Node:
    image: Path
    x: float
    y: float
    yaw: float


class TopologicalRoute:
    def __init__(self, nodes: list[Node], edges: list[tuple[int, int]]):
        if not nodes:
            raise ValueError('Empty topological map')
        self.nodes = nodes
        self.adj = [[] for _ in nodes]
        for a, b in edges:
            if a == b or min(a, b) < 0 or max(a, b) >= len(nodes):
                raise ValueError(f'Invalid edge: {(a, b)}')
            length = math.hypot(nodes[a].x - nodes[b].x, nodes[a].y - nodes[b].y)
            if length <= 0:
                raise ValueError('Zero-length topological edge')
            self.adj[a].append((b, length))
            self.adj[b].append((a, length))

    def shortest_path(self, start: int, goal: int) -> list[int]:
        if not 0 <= start < len(self.nodes) or not 0 <= goal < len(self.nodes):
            raise ValueError('Node index out of range')
        queue = [(0.0, start)]
        cost = {start: 0.0}
        parent = {}
        while queue:
            distance, node = heapq.heappop(queue)
            if distance != cost[node]:
                continue
            if node == goal:
                route = [node]
                while route[-1] in parent:
                    route.append(parent[route[-1]])
                return route[::-1]
            for nxt, edge_cost in self.adj[node]:
                candidate = distance + edge_cost
                if candidate < cost.get(nxt, math.inf):
                    cost[nxt], parent[nxt] = candidate, node
                    heapq.heappush(queue, (candidate, nxt))
        raise ValueError('Goal is disconnected from start')


class RouteFollower:
    def __init__(self, route: list[int], radius: int = 3,
                 subgoal_offset: int = 2, arrival_distance: float = 1.5,
                 backtrack: int = 3):
        if not route or radius < 1 or subgoal_offset < 1 or arrival_distance <= 0:
            raise ValueError('Invalid route-follower configuration')
        self.route = route
        self.radius = radius
        self.subgoal_offset = subgoal_offset
        self.arrival_distance = arrival_distance
        self.backtrack = backtrack
        self.cursor = 0

    def candidates(self, max_position: int | None = None) -> list[int]:
        start = max(0, self.cursor - self.backtrack)
        end = min(len(self.route), self.cursor + self.radius + 1)
        if max_position is not None:
            if max_position < self.cursor:
                raise ValueError('Progress bound is behind localized cursor')
            end = min(end, max_position + 1)
        return self.route[start:end]

    def update(self, predicted_distances: dict[int, float],
               max_position: int | None = None) -> tuple[int, int, bool]:
        """Return localized node, subgoal node, and final-goal arrival flag.

        Distance values are in the model's temporal-distance units. Search is
        local, and bounded backtracking lets localization recover from a
        similar-looking street without a global jump.
        """
        candidates = self.candidates(max_position)
        if any(n not in predicted_distances or not math.isfinite(predicted_distances[n])
               for n in candidates):
            raise ValueError('Missing or nonfinite local distance prediction')
        start = max(0, self.cursor - self.backtrack)
        best_position = min(range(start, start + len(candidates)),
                            key=lambda p: predicted_distances[self.route[p]])
        self.cursor = max(self.cursor - 2, min(self.cursor + 1, best_position))
        closest = self.route[self.cursor]
        subgoal = self.route[min(len(self.route) - 1, self.cursor + self.subgoal_offset)]
        arrived = (self.cursor == len(self.route) - 1 and
                   predicted_distances[closest] <= self.arrival_distance)
        return closest, subgoal, arrived
