"""Pure graph algorithms used by the Forest Arena simulation."""

from __future__ import annotations

import heapq
import math
from collections.abc import Mapping, Sequence
from typing import TypeAlias

Node: TypeAlias = tuple[int, int]
Graph: TypeAlias = Mapping[Node, Sequence[Node]]
Edge: TypeAlias = tuple[Node, Node]


def edge_key(start: Node, end: Node) -> Edge:
    """Return a stable, undirected key for a graph edge."""
    return tuple(sorted((start, end)))  # type: ignore[return-value]


def a_star(start: Node, goal: Node, edges: Graph, blocked: set[Edge] | frozenset[Edge] = frozenset()) -> list[Node]:
    """Find the shortest traversable path between two graph nodes."""
    if start not in edges or goal not in edges:
        return []
    frontier: list[tuple[float, Node]] = [(0.0, start)]
    came_from: dict[Node, Node | None] = {start: None}
    cost_so_far: dict[Node, float] = {start: 0.0}
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal:
            break
        for neighbor in edges[current]:
            if edge_key(current, neighbor) in blocked:
                continue
            step = math.hypot(neighbor[0] - current[0], neighbor[1] - current[1])
            new_cost = cost_so_far[current] + step
            if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                cost_so_far[neighbor] = new_cost
                estimate = math.hypot(goal[0] - neighbor[0], goal[1] - neighbor[1])
                heapq.heappush(frontier, (new_cost + estimate, neighbor))
                came_from[neighbor] = current
    if goal not in came_from:
        return []
    path: list[Node] = []
    current: Node | None = goal
    while current is not None:
        path.append(current)
        current = came_from[current]
    return list(reversed(path))


def path_cost(path: Sequence[Node]) -> float:
    """Calculate the total Euclidean length of a path."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
