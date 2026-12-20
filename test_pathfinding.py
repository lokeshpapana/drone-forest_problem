from pathfinding import a_star, edge_key, path_cost


def test_astar_chooses_a_shortest_route() -> None:
    graph = {
        (0, 0): [(1, 0), (0, 1)],
        (1, 0): [(0, 0), (2, 0)],
        (0, 1): [(0, 0), (1, 1)],
        (1, 1): [(0, 1), (2, 0)],
        (2, 0): [(1, 0), (1, 1)],
    }
    path = a_star((0, 0), (2, 0), graph)
    assert path[0] == (0, 0)
    assert path[-1] == (2, 0)
    assert path_cost(path) == 2


def test_blocked_edge_forces_alternate_route() -> None:
    graph = {
        (0, 0): [(1, 0), (0, 1)],
        (1, 0): [(0, 0), (2, 0)],
        (0, 1): [(0, 0), (1, 1)],
        (1, 1): [(0, 1), (2, 0)],
        (2, 0): [(1, 0), (1, 1)],
    }
    path = a_star((0, 0), (2, 0), graph, {edge_key((0, 0), (1, 0))})
    assert path == [(0, 0), (0, 1), (1, 1), (2, 0)]


def test_unreachable_and_unknown_nodes_return_empty_paths() -> None:
    graph = {(0, 0): [(1, 0)], (1, 0): [(0, 0)], (4, 4): []}
    assert a_star((0, 0), (4, 4), graph, {edge_key((0, 0), (1, 0))}) == []
    assert a_star((9, 9), (1, 0), graph) == []
