"""Fly-In: A complete pathfiding simulated with drones.

Contain the entry point of the entire simulation.
"""

import argparse
import sys

from src.flyin_solver import FlySolver
from src.model_drone import Drone
from src.model_node import Node
from src.parsing_map import Parsing
from src.simulation import Simulation

try:
    from src.flyin_render import FlyInRender
    GUI_AVAILABLE = True
except ImportError:
    GUI_AVAILABLE = False


def run_simulation(
    parser: Parsing,
    start_node: Node,
    end_node: Node,
    gui: "FlyInRender | None"
) -> bool:
    """Play one full simulation from a clean state.

    Drones, engine and solver are rebuilt on every call, so a restart
    starts from scratch.

    Returns:
        bool: True if the user clicked Restart, False if every drone
        arrived.
    """
    drones = [
        Drone(drone_id=i, location=start_node)
        for i in range(1, parser.nb_drones + 1)
    ]
    engine = Simulation(drones, end_node)
    solver = FlySolver(parser.nodes, parser.connections)

    if gui:
        gui.reset()

    while not engine.all_arrived:
        planned_moves = solver.get_next_moves(engine.drones, end_node)
        turn_log = engine.run_turn(planned_moves)

        if turn_log:
            print(turn_log)

        if gui and gui.draw(
            engine,
            parser.nodes,
            parser.connections,
            duration_sec=0.5
        ):
            return True
    return False


def main() -> None:
    """Parse arguments, run the simulation, and print its turn log.

    Exits the process with status 1 (after printing a message) on
    any map parsing error, a missing start or end hub, a requested
    ``--gui`` with pygame unavailable, or any exception raised while
    the simulation is running. Exits with status 0, after
    printing a short notice, if the GUI window is closed mid-run.
    """
    arg_parser = argparse.ArgumentParser(description="Fly-in Drone Simulator")
    arg_parser.add_argument(
        "map_file", type=str, help="Path to the map text file"
    )
    arg_parser.add_argument(
        "--gui", action="store_true", help="Enable graphical interface"
    )
    args = arg_parser.parse_args()

    parser = Parsing()
    try:
        parser.parse(args.map_file)
    except (ValueError, FileNotFoundError) as e:
        print(e)
        sys.exit(1)

    start_node = parser.start_node
    end_node = parser.end_node

    if start_node is None or end_node is None:
        print("Error: Map is missing hub (start or end).")
        sys.exit(1)

    gui: FlyInRender | None = None
    if args.gui:
        if not GUI_AVAILABLE:
            print("Error: Pygame not installed or flyin_render.py is missing.")
            sys.exit(1)
        gui = FlyInRender()

    try:
        while True:
            restart = run_simulation(parser, start_node, end_node, gui)

            if not restart and gui:
                print("Simulation complete. Click Restart")
                print("or close the graphical window to exit.")
                try:
                    restart = gui.wait_until_closed()
                except KeyboardInterrupt:
                    print("\nSimulation window closed.")

            if not restart:
                break
            print("--- Restart ---")
    except KeyboardInterrupt:
        print("\nSimulation aborted...")
        sys.exit(1)
    except InterruptedError as e:
        print(f"Flight aborted: {e}")
        sys.exit(0)
    except Exception as e:
        print(f"Simulation Error: {e}")
        sys.exit(1)

    if gui:
        import pygame
        pygame.quit()


if __name__ == "__main__":
    try:
        main()
    except AttributeError as e:
        print(e)
        sys.exit(1)
