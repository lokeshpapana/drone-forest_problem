# Forest Arena Rescue Simulation

An interactive pygame simulation of a drone locating stranded people in a
forest and routing them to an exit. The world uses a graph-based road network,
dynamic blocked edges, spatial tree bins, and A* pathfinding.

## Run

```powershell
py -3.11 -m pip install pygame
py -3.11 drone_arena.py
```

Controls: WASD/arrow keys move the drone, click a person to route them to the
exit, Space toggles camera follow, mouse drag pans, the wheel zooms, and Esc
quits.

## Test the algorithm without pygame

```powershell
py -3.11 -m pytest -q
```

The A* implementation lives in `pathfinding.py`, so graph behavior can be
tested independently from the graphical runtime.

## Limitations

This is a simulation, not a real search-and-rescue system. It has no GPS,
terrain data, collision physics, sensor input, or real drone control. Rescue
paths are planned on the generated road graph and become unavailable when all
routes are blocked.
