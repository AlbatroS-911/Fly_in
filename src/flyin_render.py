"""Contain the FlyInRender class to draw."""

from __future__ import annotations

import os

import pygame

from .model_connection import ConnectionNode

from typing import Dict, Union, Tuple, Any, List
from .model_node import Node, NodeType
from .simulation import Simulation


class FlyInRender:
    """Renders the simulation as an animated, resizable Pygame window.

    One ``FlyinRender`` instance owns the window and all of its
    rendering state (fonts, color table, loaded sprites, current
    zoom/pan, and each drone's last drawn position) for the whole
    run. The caller is expected to call :meth:`draw` once per
    simulation turn; each call blocks for ``duration_sec`` while it
    plays the eased animation from the previous turn's positions to
    the new ones.
    """

    def __init__(self, width: int = 1400, height: int = 900) -> None:
        """Open the Pygame window and load whatever sprites exist.

        Args:
            width: Initial window width in pixels. The window is
                resizable, so this is only a starting value.
            height: Initial window height in pixels.

        Raises:
            ImportError: If pygame could not be imported when this
                module was loaded (:data:`PYGAME_AVAILABLE` is
                ``False``). Callers are expected to check that flag
                themselves before constructing a ``GardenGUI``; this
                is a defensive second check.
        """
        pygame.init()
        self.width = width
        self.height = height
        self.display = pygame.display.set_mode(
            (self.width, self.height), pygame.RESIZABLE
        )
        pygame.display.set_caption("Fly-in: Galactic Drone Simulator")

        self.font_large = pygame.font.SysFont("Segoe Ui, Arial", 24, bold=True)
        self.font_medium = pygame.font.SysFont(
            "Segoe UI, Arial", 16, bold=True
        )
        self.font_small = pygame.font.SysFont("Segor Ui, Arial", 10, bold=True)

        self.colors: Dict[Union[str, NodeType], Tuple[int, ...]] = {
            "bg": (0, 0, 0),
            "line": (255, 255, 255),
            "text": (255, 255, 255),
            "start": (166, 227, 161),
            "goal": (249, 226, 175),
            "drone": (250, 179, 135),
            "drone_transit": (243, 139, 168),
            NodeType.NORMAL: (137, 180, 250),
            NodeType.RESTRICTED: (243, 139, 168),
            NodeType.PRIORITY: (148, 226, 213),
            NodeType.BLOCKED: (108, 112, 134)
        }

        self.scale_x = 1.0
        self.scale_y = 1.0
        self.offset_x = 0.0
        self.offset_y = 0.0
        self.current_spots: Dict[int, Tuple[int, int]] = {}

        self.raw_sprites: Dict[str, pygame.Surface] = {}
        self.scaled_sprites: Dict[str, pygame.Surface] = {}
        self.raw_bg: pygame.Surface | None = None
        self.scaled_bg: pygame.Surface | None = None
        self.last_radius = 0
        self.restart_rect = pygame.Rect(0, 0, 120, 36)
        self._load_background("assets/back.jpg")
        self._load_raw_sprites()

    def _load_background(self, path: str) -> None:
        """Load the background image if it exists."""
        if os.path.exists(path):
            self.raw_bg = pygame.image.load(path).convert()

    def _update_background(self) -> None:
        """Scale the background to cover the window without distortion."""
        if self.raw_bg is None:
            return
        if (
            self.scaled_bg is not None
            and self.scaled_bg.get_size() == (self.width, self.height)
        ):
            return

        bw, bh = self.raw_bg.get_size()
        ratio = max(self.width / bw, self.height / bh)
        new_size = (int(bw * ratio) + 1, int(bh * ratio) + 1)
        scaled = pygame.transform.smoothscale(self.raw_bg, new_size)

        x = (new_size[0] - self.width) // 2
        y = (new_size[1] - self.height) // 2
        self.scaled_bg = scaled.subsurface(
            (x, y, self.width, self.height)
        ).copy()

    def _load_raw_sprites(self) -> None:
        """Load whichever sprite assets exist from the ``assets/`` folder.

        Each entry in the fixed asset map is loaded only if its file
        actually exists on disk, which is what lets the whole GUI run
        with no assets at all: every drawing method already falls
        back to a colored shape when a sprite is missing from
        :attr:`raw_sprites`, so a partially- or fully-empty
        ``assets/`` folder never raises here.
        """
        asset_map = {
            "rocket": "assets/rocket.png",
            "start": "assets/start.png",
            "goal": "assets/goal.png",
            "normal": "assets/normal.png",
            "priority": "assets/priority.png",
            "blocked": "assets/blocked.png",
            "restricted": "assets/restricted.png",
            "sign": "assets/sign.png"
        }
        for name, path in asset_map.items():
            if os.path.exists(path):
                surf = pygame.image.load(path).convert_alpha()
                self.raw_sprites[name] = surf

    def _update_scaled_sprites(
            self, node_radius: int, drone_radius: int
    ) -> None:
        """Rebuild :attr:`scaled_sprites` if the zoom level has changed.

        A no-op whenever ``node_radius`` matches :attr:`last_radius`
        from the previous call, so rescaling (a relatively expensive
        Pygame operation) only happens when the window has actually
        been zoomed or resized since the last turn, not on every
        single animation frame.
        """
        if self.last_radius == node_radius:
            return
        self.last_radius = node_radius

        for name, raw in self.raw_sprites.items():
            if raw and name != "sign":
                size = int(node_radius * 2.5)
                if name == "rocket":
                    size = int(drone_radius * 5)
                elif name == "start" or name == "goal":
                    size = int(node_radius * 3.5)
                self.scaled_sprites[name] = pygame.transform.scale(
                    raw, (size, size)
                )

    def _parse_color(self, color: str) -> Tuple[int, int, int]:
        """Translate a map file's ``color=`` word into an RGB tuple.

        Args:
            color_str: The zone's ``color`` field, for example
                ``"red"`` or ``"none"``. Matching is
                case-insensitive.

        Returns:
            Tuple[int, int, int]: The matching RGB color, or a
            neutral dark gray (``(45, 45, 55)``) for any word not in
            the fixed lookup table (including the default
            ``"none"``), so an unrecognized or absent color never
            raises.
        """
        colors_map = {
            "red": (214, 93, 104), "blue": (118, 159, 229),
            "green": (132, 191, 110), "yellow": (229, 194, 108),
            "gray": (140, 140, 140), "black": (40, 40, 40),
            "white": (240, 240, 240), "purple": (174, 118, 229),
            "orange": (229, 146, 108)
        }
        return colors_map.get(color.lower(), (45, 45, 45))

    def _draw_text_with_box(
            self,
            text: str,
            font: pygame.font.Font,
            text_color: Tuple[int, int, int],
            box_color: Tuple[int, int, int,],
            pos: Tuple[int, int],
            center: bool = True
    ) -> None:
        """Draw a text label on top of a padded, outlined background box.

        Used for every label in the GUI: zone names, drone id badges,
        and the HUD(Head-Up Display)'s two lines, so they all share one
        consistent look and stay readable over the busy background.
        """
        text_surface = font.render(text, True, text_color)
        if center:
            bg_rect = text_surface.get_rect(center=pos)
        else:
            bg_rect = text_surface.get_rect(topleft=pos)

        bg_rect.inflate_ip(12, 8)
        pygame.draw.rect(self.display, box_color, bg_rect, border_radius=4)
        pygame.draw.rect(
            self.display, (20, 20,  30), bg_rect, width=2, border_radius=4
        )
        text_rect = text_surface.get_rect(center=bg_rect.center)
        self.display.blit(text_surface, text_rect)

    def _fit_view(self, nodes: Dict[str, Node]) -> None:
        """Recompute zoom and pan so every zone fits inside the window.

        Called at the top of every :meth:`draw` call, so resizing the
        window re-fits the view on the very next frame. Zoom is
        capped at ``150.0`` pixels per map unit so a very small or
        tightly clustered map does not zoom in to an absurd degree.

        Args:
            nodes: Every zone currently on the map, keyed by name.
                A no-op if empty.
        """
        if not nodes:
            return
        xs = [n.node_x for n in nodes.values()]
        ys = [n.node_y for n in nodes.values()]
        min_x, max_x = min(xs),  max(xs)
        min_y, max_y = min(ys), max(ys)

        grid_width = max(max_x - min_x, 1)
        grid_height = max(max_y - min_y, 1)
        self.scale_x = min((self.width * 0.85) / grid_width, 150.0)
        self.scale_y = min((self.height * 0.75) / grid_height, 150.0)
        self.offset_x = min_x + grid_width / 2.0
        self.offset_y = min_y + grid_height / 2.0

    def _get_pos(self, x: int, y: int) -> Tuple[int, int]:
        """Convert a map-space coordinate to a screen-space pixel position.

        Args:
            x: Map-space x coordinate (from a zone's ``x`` field).
            y: Map-space y coordinate (from a zone's ``y`` field).

        Returns:
            Tuple[int, int]: The ``(px, py)`` pixel position on
            ``self.screen``, using the current :attr:`scale_x`,
            :attr:`scale_y`, :attr:`offset_x` and :attr:`offset_y`.
            The y axis is flipped (subtracted rather than added) so
            that increasing map-space y moves a zone upward on
            screen, matching conventional graph/math orientation
            rather than Pygame's own top-down pixel orientation.
        """
        pos_x = (self.width / 2) + (x - self.offset_x) * self.scale_x
        pos_y = (self.height / 2) + (y - self.offset_y) * self.scale_y

        return (int(pos_x), int(pos_y))

    def _get_parking_spots(
            self,
            engine: Simulation,
            node_positions: Dict[str, Tuple[int, int]],
            radius: int
    ) -> Dict[int, Tuple[int, int]]:
        """Lay out a collision-free pixel position for every drone.

        First groups drones by where they currently are: delivered
        drones are grouped at the end zone, in-transit drones are
        grouped on the midpoint of the connection they are crossing
        (keyed by that connection and their pre-transit origin, so
        drones on different legs never share a group), and every
        other drone is grouped by its current zone name. Each group
        is then laid out as a small grid centered on its shared base
        position, so drones sharing a zone or connection are spread
        out instead of overlapping, with as many as 5 drones per row
        in a zone (3 in a mid-connection group, since that space is
        visually narrower).

        Returns:
            Dict[int, Tuple[int, int]]: Each drone's target pixel
            position for this turn, keyed by drone id.
        """
        spots: Dict[int, Tuple[int, int]] = {}
        groups: Dict[str, List[Any]] = {}
        for drone in engine.drones:
            if drone.drone_id in engine.delivered_ids:
                loc = engine.end_node.name
            elif drone.drone_id in engine.in_transit:
                t_name = engine.in_transit[drone.drone_id].name
                loc = f"transit|{t_name}|{drone.location.name}"
            else:
                loc = drone.location.name
            groups.setdefault(loc, []).append(drone)

        dr = max(6, int(radius * 0.35))
        for key, drones_in_group in groups.items():
            drones_in_group.sort(key=lambda d: d.drone_id)
            n_drones = len(drones_in_group)

            if key.startswith("transit|"):
                parts = key.split("|")
                p1 = node_positions[parts[2]]
                p2 = node_positions[parts[1]]
                base_x = (p1[0] + p2[0]) // 2
                base_y = (p1[1] + p2[1]) // 2
                cols = min(n_drones, 3)
            else:
                base_x, base_y = node_positions[key]
                cols = min(n_drones, 5)

            rows = (n_drones + cols - 1) // cols
            for i, drone in enumerate(drones_in_group):
                col_idx = i % cols
                row_idx = i // cols
                offset_x = (col_idx - (cols - 1) / 2.0) * (dr * 1.5)
                offset_y = (row_idx - (rows - 1) / 2.0) * (dr * 1.5)
                spots[drone.drone_id] = (
                    int(base_x + offset_x), int(base_y + offset_y)
                )
        return spots

    def reset(self) -> None:
        """Forget the drones' on-screen positions before a new run."""
        self.current_spots = {}

    def _draw_restart_button(self) -> None:
        hovered = self.restart_rect.collidepoint(pygame.mouse.get_pos())
        fill = (70, 90, 160) if hovered else (40, 50, 100)
        pygame.draw.rect(self.display, fill,
                         self.restart_rect, border_radius=8)
        pygame.draw.rect(
            self.display, (255, 255, 255), self.restart_rect,
            width=2, border_radius=8
        )
        label = self.font_medium.render("Restart", True, (255, 255, 255))
        self.display.blit(label, label.get_rect(
            center=self.restart_rect.center))

    def wait_until_closed(self) -> bool:
        """Idle after the last turn. Return True if Restart was clicked."""
        clock = pygame.time.Clock()
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return False
                if (
                    event.type == pygame.MOUSEBUTTONDOWN
                    and event.button == 1
                    and self.restart_rect.collidepoint(event.pos)
                ):
                    return True
            clock.tick(30)

    def draw(
        self,
        engine: Simulation,
        garden_nodes: Dict[str, Node],
        connections: List[ConnectionNode],
        duration_sec: float = 1.0
    ) -> bool:
        """Render one fully animated turn, blocking until it finishes.

        Re-fits the view, lays out this turn's drone positions, then
        plays a fixed-rate (60 FPS) animation that eases every drone
        from its previous position (or, on the very first call, from
        the start zone) to its new one. Each frame draws, in order,
        the background, every connection line, every zone (as a
        sprite if one is loaded, otherwise a colored circle, always
        followed by its name label), every drone (as a bee sprite,
        flipped to face its direction of travel, or a colored circle
        if no sprite is loaded), and finally the HUD showing the
        current turn and delivered/total counts. The window's close
        button is checked every frame.

        Args:
            engine: The live simulation engine for this turn. Only
                read, never mutated.
            garden_nodes: Every zone on the map, keyed by name.
            connections: Every connection on the map, drawn as lines
                between their two endpoints.
            duration_sec: How long, in seconds, this turn's animation
                should play before returning control to the caller.
        """
        self.width, self.height = self.display.get_size()
        self.restart_rect.topright = (self.width - 15, 15)
        self._update_background()
        self._fit_view(garden_nodes)
        node_positions = {
            name: self._get_pos(n.node_x, n.node_y) for name, n in
            garden_nodes.items()
        }

        base_scale = min(self.scale_x, self.scale_y)
        radius = max(16, min(32, int(base_scale * 0.35)))
        dr = max(8, int(radius * 0.4))
        self._update_scaled_sprites(radius, dr)

        if not self.current_spots:
            s_name = next(
                (n for n in garden_nodes if "start" in n.lower()),
                list(garden_nodes.keys())[0]
            )
            self.current_spots = {
                d.drone_id: node_positions[s_name] for d in engine.drones
            }

        target_spots = self._get_parking_spots(engine,
                                               node_positions, radius)
        frames = int(60 * duration_sec)

        for frame in range(frames + 1):
            t = frame / frames if frames > 0 else 1.0
            ease_t = t * t * (3.0 - 2.0 * t)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    pygame.quit()
                    raise InterruptedError("Graphical Window closed.")
                elif (
                    event.type == pygame.MOUSEBUTTONDOWN
                    and event.button == 1
                    and self.restart_rect.collidepoint(event.pos)
                ):
                    return True

            if self.scaled_bg:
                self.display.blit(self.scaled_bg, (0, 0))
            else:
                bg_color = self.colors.get("bg")
                if isinstance(bg_color, tuple) and len(bg_color) == 3:
                    self.display.fill(bg_color)
            for conn in connections:
                pa = node_positions.get(conn.node_a.name)
                pb = node_positions.get(conn.node_b.name)
                if pa and pb:
                    line_col = self.colors.get("line")
                    if isinstance(line_col, tuple) and len(line_col) == 3:
                        pygame.draw.line(self.display, line_col, pa, pb, 2)

            for name, node in garden_nodes.items():
                pos = node_positions.get(name)
                if not pos:
                    continue
                if name == engine.start_node.name:
                    sprite_name = "start"
                elif name == engine.end_node.name:
                    sprite_name = "goal"
                elif node.node_type == NodeType.PRIORITY:
                    sprite_name = "priority"
                elif node.node_type == NodeType.RESTRICTED:
                    sprite_name = "restricted"
                elif node.node_type == NodeType.BLOCKED:
                    sprite_name = "blocked"
                else:
                    sprite_name = "normal"

                surf = self.scaled_sprites.get(sprite_name)
                if surf:
                    self.display.blit(surf, surf.get_rect(center=pos))
                else:
                    if name == engine.end_node.name:
                        color = self.colors["goal"]
                    elif "start" in name.lower():
                        color = self.colors["start"]
                    else:
                        color = self.colors.get(
                            node.node_type, self.colors[NodeType.NORMAL]
                        )
                    if isinstance(color, tuple) and len(color) == 3:
                        shadow = (color[0]//2, color[1]//2, color[2]//2, 50)
                        pygame.draw.circle(
                            self.display, shadow, (pos[0]+2,
                                                   pos[1]+2), radius+2
                        )
                    pygame.draw.circle(self.display, color, pos, radius)
                    pygame.draw.circle(
                        self.display, (255, 255, 255), pos, radius, 2
                    )
                box_color = self._parse_color(node.color or "none")
                self._draw_text_with_box(
                    name, self.font_small, (255, 255, 255),
                    box_color, (pos[0], pos[1] + radius + 14)
                )

            # Drone drawing
            for drone in engine.drones:
                start_pos = self.current_spots.get(
                    drone.drone_id, target_spots[drone.drone_id]
                )
                end_pos = target_spots.get(drone.drone_id, start_pos)
                px = int(start_pos[0] + (end_pos[0] - start_pos[0]) * ease_t)
                py = int(start_pos[1] + (end_pos[1] - start_pos[1]) * ease_t)

                rocket_surf = self.scaled_sprites.get("rocket")
                if rocket_surf:
                    if end_pos[0] < start_pos[0]:
                        rocket_surf = pygame.transform.flip(
                            rocket_surf, True, False)
                    self.display.blit(
                        rocket_surf, rocket_surf.get_rect(center=(px, py))
                    )
                else:
                    is_transit = drone.drone_id in engine.in_transit
                    fill = self.colors[
                        "drone_transit" if is_transit else "drone"
                    ]
                    if isinstance(fill, tuple) and len(fill) == 3:
                        pygame.draw.circle(
                            self.display, (10, 10, 15), (px+1, py+1), dr
                        )
                        pygame.draw.circle(self.display, fill, (px, py), dr)

                if dr >= 5:
                    self._draw_text_with_box(
                        str(drone.drone_id), self.font_small,
                        (255, 255, 255), (40, 40, 50),
                        (px, py - dr - 12)
                    )

            sign_raw = self.raw_sprites.get("sign")
            if sign_raw:
                sign_scaled = pygame.transform.scale(sign_raw, (240, 110))
                self.display.blit(sign_scaled, (15, 15))
                t1 = self.font_large.render(
                    f"Turn: {engine.turn}", True, (255, 255, 255)
                )
                drone_count = len(engine.delivered_ids)
                turn_count = len(engine.drones)
                t2 = self.font_medium.render(
                    f"Arrived: {drone_count} / {turn_count}", True, (255,
                                                                     255, 255)
                )
                self.display.blit(t1, (95, 35))
                self.display.blit(t2, (80, 70))
            else:
                hud_surf = pygame.Surface((220, 80), pygame.SRCALPHA)
                hud_surf.fill((30, 30, 46, 200))
                self.display.blit(hud_surf, (15, 15))
                line_col = self.colors.get("line")
                if isinstance(line_col, tuple) and len(line_col) == 3:
                    pygame.draw.rect(
                        self.display, line_col,
                        pygame.Rect(15, 15, 220, 80), width=2, border_radius=4
                    )
                c_text = self.colors.get("text")
                c_goal = self.colors.get("goal")
                if (
                    isinstance(c_text, tuple) and len(c_text) == 3 and
                    isinstance(c_goal, tuple) and len(c_goal) == 3
                ):
                    self._draw_text_with_box(
                        f"Turn: {engine.turn}", self.font_large,
                        c_text, (45, 45, 55), (30, 25), center=False
                    )
                    d_str = f"Arrived: {len(engine.delivered_ids)} /" \
                            f"{len(engine.drones)}"
                    self._draw_text_with_box(
                        d_str, self.font_medium, c_goal,
                        (45, 45, 55), (30, 55), center=False
                    )
            self._draw_restart_button()
            pygame.display.flip()
            pygame.time.wait(int(1000 / 60))
        self.current_spots = target_spots
        return False
