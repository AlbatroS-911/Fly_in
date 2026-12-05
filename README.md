*This project has been created as part of the 42 curriculum by tokrabem.*

# Fly_in

Pathfinding algorithm project coupled with a graphical visualisation.

## Description

**Fly_in** routes a fleet of drones from a central base (`start_hub`) to a
target zone (`end_hub`) through a network of connected zones, in as few
simulation turns as possible.

The network is described by a plain text map file. Every zone has a type
(`normal`, `priority`, `restricted`, `blocked`), a capacity
(`max_drones`) and every connection has its own capacity
(`max_link_capacity`). The program must:

- parse and validate the map, with clear error messages;
- plan a conflict-free route for every drone (zone and connection capacities,
  movement costs, waiting, restricted zones that take two turns);
- simulate the flight turn by turn and print one line per turn;
- show the simulation visually (graphical window).

### Overview

| Component | File | Role |
|-----------|------|------|
| Entry point | `fly_in.py` | CLI, main loop, restart handling |
| Parser | `src/parsing_map.py` | Reads and validates the map file |
| Models | `src/model_node.py`, `src/model_connection.py`, `src/model_drone.py` | Pydantic models for zones, connections and drones |
| Solver | `src/flyin_solver.py` | Multi-drone pathfinding on a time-expanded graph |
| Engine | `src/simulation.py` | Applies the planned moves turn by turn and validates the rules |
| Renderer | `src/flyin_render.py` | Pygame window (animation, HUD, restart button) |

The project is fully object-oriented, typed (`mypy`) and `flake8` compliant.
No graph library is used: the graph, BFS, Dijkstra and A* are implemented by
hand.

## Instructions

### Requirements

- Python 3.10 or later (developed with Python 3.13)
- [uv](https://docs.astral.sh/uv/) to manage the environment
- Dependencies: `pygame` (graphical interface) and `pydantic` (data models)

### Makefile rules

```bash
make install   # install the dependencies
make run ARGS="maps/easy/01_linear_path.txt"          # terminal output only
make run ARGS="maps/easy/01_linear_path.txt --gui"    # with the graphical window
make debug     # run the main script under pdb
make clean     # remove __pycache__, .mypy_cache, ...
make lint      # flake8 + mypy with the mandatory flags
```

Without the Makefile:

```bash
uv run python fly_in.py <map_file> [--gui]
```

### Command line

| Argument | Description |
|----------|-------------|
| `map_file` | Path to the map text file |
| `--gui` | Open the Pygame window |

The program exits with status `1` and a one-line message on any parsing
error, an unreachable destination, or a rule violation during the
simulation. Closing the window mid-run exits cleanly with status `0`.

### Map format

```
nb_drones: 5

start_hub: hub 0 0 [color=green]
end_hub: goal 10 10 [color=yellow]
hub: roof1 3 4 [zone=restricted color=red]
hub: corridorA 4 3 [zone=priority color=green max_drones=2]
hub: obstacleX 5 5 [zone=blocked color=gray]

connection: hub-roof1
connection: hub-corridorA
connection: corridorA-goal [max_link_capacity=2]
```

- `nb_drones` is a positive integer and must be defined exactly once.
- Exactly one `start_hub` and one `end_hub`.
- Zone names cannot contain dashes or spaces; coordinates are integers.
- Metadata is optional, in brackets, in any order: `zone`, `color`,
  `max_drones` (zones) and `max_link_capacity` (connections).
- `max_drones` is ignored on the start and end zones (no capacity limit).
- A connection is bidirectional; `a-b` and `b-a` are the same connection.
- `#` starts a comment.

### Parser errors

The parser reads the declarations first, validates the global structure, then
resolves the connections. Every error stops the program with a line number
and a cause, for example:

```
Parsing Error: map must have a start_hub
Parsing Error (Line 2): nb_drones must be a positive integer (got 0)
Parsing Error (Line 9): connection uses unknown zone 'zzz'
Parsing Error (Line 4): invalid zone type 'foo'
```

## Algorithm choices and implementation strategy

### 1. Time-expanded graph

Plain shortest-path search is not enough: two drones can follow the same
shortest path and still collide on capacities. The solver therefore searches
in the **time-expanded graph**, where a state is a pair `(zone, turn)`.
Time becomes an explicit dimension, so waiting, capacities and multi-turn
moves are all handled by the same search.

From a state `(zone, t)` a drone can:

- **wait** on the zone, if the zone still has room at turn `t + 1`
  (the start zone is unlimited);
- **move** to a non-blocked neighbour. The arrival turn is `t + cost`, with a
  cost of 1 for `normal` and `priority` zones and 2 for `restricted` zones.

A restricted move is stored as two consecutive entries of the path: the first
one is the flight on the connection, the second one is the landing. This
guarantees that the drone cannot wait on the connection, as required.

### 2. A* with an exact heuristic

For each drone, the solver runs an A* search over `(zone, turn)` states:

- `g` is the number of turns taken so far;
- `h` is the true remaining cost to the goal, computed once for the whole map
  by a Dijkstra search started from the end zone. Because it ignores
  capacities it never overestimates, so the heuristic is admissible and the
  search is guided straight toward the goal;
- among paths with the same `f`, paths crossing more **priority** zones are
  preferred (secondary key in the priority queue), which implements the
  "prefer priority zones" rule without ever costing extra turns.

### 3. Sequential planning with reservation tables

Drones are planned **one after another**. Once a path is found, it is
written into two reservation tables:

- `node_reservations[(zone, turn)]`: drones present in a zone at a turn;
- `link_reservations[(connection, turn)]`: drones using a connection at a turn.

The next drone's A* treats full entries as unavailable. The result is
conflict-free by construction: drones are naturally spread over several
routes when the shortest one saturates, and wait when needed. The start and
end zones are exempt from the zone capacity, as the subject specifies.

### 4. Safety nets

- A **BFS reachability check** (ignoring capacities) runs before planning and
  reports an unreachable end zone immediately.
- The full plan is computed **once** and cached, then replayed turn by turn;
  nothing is recomputed during the simulation.
- The **simulation engine re-validates** zone capacities every turn
  independently of the solver and raises an error if a rule is broken.

### 5. Simulation engine

Each turn is processed in a fixed order, which matches the subject's rules:

1. **Landings**: drones that were in flight toward a restricted zone arrive.
2. **Departures**: drones start their planned move. A drone leaving a zone
   frees its place for the same turn.
3. **Validation**: capacities are checked.
4. The log line of the turn is built, sorted by drone id.

A drone that reaches the end zone is delivered and no longer tracked.

### Complexity

Let `V` be the number of zones, `E` the number of connections, `D` the
number of drones and `T` the length of the longest path (in turns).

- Heuristic (Dijkstra): `O((V + E) log V)`, computed once.
- One A* search explores at most `V * T` states, each with at most
  `deg + 1` successors, so about `O((V + E) * T * log(V * T))`. Paths are kept
  as lists inside the queue, which adds up to `O(T)` per pushed state.
- Whole plan: `D` searches, about `O(D * (V + E) * T * log(V * T))`.
- Memory: `O(V * T)` for one search, plus `O(D * T)` for the reservation
  tables and the stored plan.

### Limitations

Planning drones one by one is fast and always conflict-free, but it is a
greedy strategy: the drone planned first gets the best route, and the total
number of turns is not guaranteed to be globally optimal on every map.

## Visual representation

Run with `--gui` to open a resizable Pygame window with a space theme.

- **Network view**: the map is automatically zoomed and centred to fit the
  window, and is recomputed if the window is resized.
- **Zone types** are shown with different sprites: start, goal, normal,
  priority, restricted and blocked zones are immediately recognisable.
- **Zone labels** use the `color=` value of the map file as a background, so
  the colours defined in the map are visible on screen.
- **Drones** are drawn as rockets with their id above them. Several drones in
  the same zone are laid out in a small grid; drones in flight toward a
  restricted zone are drawn halfway along the connection.
- **Animation**: every turn is animated with an ease-in/ease-out movement at
  60 frames per second, and rockets flip toward their direction of travel.
- **HUD**: the current turn and the number of delivered drones
  (`Arrived: n / total`) are always visible.
- **Restart button**: a button in the top-right corner restarts the whole
  simulation from the beginning, during the run or once all drones have
  arrived. The terminal then prints `--- Restart ---`.
- **Fallback**: if an image is missing from `assets/`, the renderer falls
  back to coloured circles, so the program never crashes for lack of assets.

Why it helps: the animation makes bottlenecks, waiting drones and the use of
parallel routes visible at a glance, which is much harder to see in the
plain text log.

## Example

Input (`maps/easy/01_linear_path.txt`, with 2 drones):

```
# Easy Level 1: Simple linear path
nb_drones: 2

start_hub: start 0 0 [color=green]
hub: waypoint1 1 0 [color=blue]
hub: waypoint2 2 0 [color=blue]
end_hub: goal 3 0 [color=red]

connection: start-waypoint1
connection: waypoint1-waypoint2
connection: waypoint2-goal
```

Expected output (one line per turn, 4 turns, under the target of 6):

```
D1-waypoint1
D1-waypoint2 D2-waypoint1
D1-goal D2-waypoint2
D2-goal
```

Output format (as required by the subject):

- one line per turn, movements separated by spaces;
- `D<ID>-<zone>` for a drone arriving in a zone;
- `D<ID>-<connection>` for a drone in flight toward a restricted zone, shown
  as `<zoneA>-<zoneB>` (names in alphabetical order);
- drones that do not move are omitted; delivered drones are no longer listed.

Counting the turns of a run:

```bash
make run ARGS="maps/easy/01_linear_path.txt" | wc -l
```

### Performance targets

| Level | Target |
|-------|--------|
| Easy | fewer than 10 turns |
| Medium | 10 to 30 turns |
| Hard | fewer than 60 turns |
| Challenger (optional) | beat the reference record of 45 turns |

## Project structure

```
.
├── fly_in.py              # entry point
├── Makefile
├── README.md
├── maps/                  # test maps
├── assets/                # sprites and background used by the GUI
└── src/
    ├── flyin_render.py    # Pygame renderer
    ├── flyin_solver.py    # time-expanded A* solver
    ├── model_connection.py
    ├── model_drone.py
    ├── model_node.py
    ├── parsing_map.py     # map parser and validation
    └── simulation.py      # turn-by-turn engine
```

## Resources

### References

- [Amit Patel, *Introduction to the A\* Algorithm* and game programming notes](https://theory.stanford.edu/~amitp/GameProgramming/)
- [Pathfinding video playlist](https://www.youtube.com/watch?v=-L-WgKMFuhE&list=PLFt_AvWsXl0cq5Umv3pMC9SPnKjfp9eGW)
- David Silver, *Cooperative Pathfinding* (AIIDE 2005): the idea of searching
  in space-time with a reservation table, which this project's solver follows
- [Pydantic documentation](https://docs.pydantic.dev/)
- [Pygame documentation](https://www.pygame.org/docs/)
- [flake8](https://flake8.pycqa.org/), [mypy](https://mypy.readthedocs.io/) and
  [PEP 257](https://peps.python.org/pep-0257/) (docstring conventions)
- [uv documentation](https://docs.astral.sh/uv/)

### How AI was used

AI was used as an assistant, not as a code generator for the core
logic. Every suggestion was read, tested and understood before being kept.

- **Code review and debugging**: finding bugs in the parser, the solver, the
  simulation and the renderer (wrong attribute names, misplaced Pydantic
  `Config` classes, a validation step that was never called, indexing and
  coordinate typos).
- **Lint and typing**: understanding and fixing `flake8` and `mypy` errors.
- **Parser design**: discussing the two-phase parsing (declarations, then
  validation, then connections) and the clearer error messages.
- **Graphical interface**: help with the scaled background image, the
  text positioning on the HUD, the theme change and the restart button.
- **Documentation**: drafting and structuring this README from the subject and
  the implementation.
