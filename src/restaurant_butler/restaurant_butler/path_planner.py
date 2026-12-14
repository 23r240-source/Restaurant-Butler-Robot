"""A* global path planner for the French Door Cafe Butler."""

import heapq
import math
from typing import List, Optional, Tuple

Point = Tuple[float, float]
Cell = Tuple[int, int]


class AStarPlanner:
    """Grid-based A* planner with clearance for the robot footprint."""

    def __init__(
        self,
        resolution: float = 0.10,
        robot_clearance: float = 0.45,
    ):
        self.resolution = resolution
        self.clearance = robot_clearance

        # Restrict navigation to the usable interior of the restaurant.
        self.x_min = -5.50
        self.x_max = 5.50
        self.y_min = -4.00
        self.y_max = 4.00

        self.nx = int(round(
            (self.x_max - self.x_min) / resolution
        )) + 1
        self.ny = int(round(
            (self.y_max - self.y_min) / resolution
        )) + 1

        # Rectangles are xmin, xmax, ymin, ymax.
        # Coordinates are taken from restaurant_ignition.sdf.
        self.rectangles = [
            # Kitchen counter
            (-5.20, -2.40, 2.40, 3.20),

            # Three fixed obstacle boxes
            (-1.05, -0.55, 2.55, 3.05),
            (-1.15, -0.65, 0.55, 1.05),
            (-1.15, -0.65, -1.75, -1.25),
        ]

        # Fixed cylindrical obstacle.
        self.circles = [
            (0.50, -1.20, 0.25),
        ]

        # Fixed dining table footprints: 1.3 m x 0.9 m.
        # Table positions are unchanged from the Gazebo world.
        self.table_rectangles = [
            (0.55, 1.85, 1.85, 2.75),    # Table 1
            (0.55, 1.85, -0.65, 0.25),   # Table 2
            (0.55, 1.85, -3.15, -2.25),  # Table 3
        ]

        # Robot footprint clearance around dining tables.
        self.table_clearance = 0.45

    def _to_cell(self, point: Point) -> Cell:
        x, y = point
        ix = int(round((x - self.x_min) / self.resolution))
        iy = int(round((y - self.y_min) / self.resolution))
        return ix, iy

    def _to_world(self, cell: Cell) -> Point:
        ix, iy = cell
        return (
            self.x_min + ix * self.resolution,
            self.y_min + iy * self.resolution,
        )

    def is_free(self, point: Point) -> bool:
        """Check map limits and clearance from every fixed obstacle."""
        x, y = point
        margin = self.clearance

        if not (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
        ):
            return False

        for xmin, xmax, ymin, ymax in self.rectangles:
            nearest_x = min(max(x, xmin), xmax)
            nearest_y = min(max(y, ymin), ymax)

            distance = math.hypot(
                x - nearest_x,
                y - nearest_y,
            )

            if distance <= margin:
                return False

        # Keep the robot outside all dining table footprints.
        for xmin, xmax, ymin, ymax in self.table_rectangles:
            nearest_x = min(max(x, xmin), xmax)
            nearest_y = min(max(y, ymin), ymax)

            distance = math.hypot(
                x - nearest_x,
                y - nearest_y,
            )

            if distance <= self.table_clearance:
                return False

        for cx, cy, radius in self.circles:
            if math.hypot(x - cx, y - cy) <= radius + margin:
                return False

        return True

    @staticmethod
    def _heuristic(a: Cell, b: Cell) -> float:
        """Octile distance for an eight-connected grid."""
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])

        return (
            max(dx, dy)
            + (math.sqrt(2.0) - 1.0) * min(dx, dy)
        )

    def _neighbors(self, cell: Cell):
        ix, iy = cell

        directions = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (1, 1, math.sqrt(2.0)),
        ]

        for dx, dy, cost in directions:
            nxt = (ix + dx, iy + dy)

            if not (
                0 <= nxt[0] < self.nx
                and 0 <= nxt[1] < self.ny
            ):
                continue

            if not self.is_free(self._to_world(nxt)):
                continue

            # Prevent diagonal movement through obstacle corners.
            if dx != 0 and dy != 0:
                side_x = (ix + dx, iy)
                side_y = (ix, iy + dy)

                if not self.is_free(self._to_world(side_x)):
                    continue
                if not self.is_free(self._to_world(side_y)):
                    continue

            yield nxt, cost * self.resolution

    def _segment_is_clear(self, a: Point, b: Point) -> bool:
        distance = math.dist(a, b)
        spacing = self.resolution * 0.4
        steps = max(1, math.ceil(distance / spacing))

        for i in range(steps + 1):
            fraction = i / steps
            point = (
                a[0] + fraction * (b[0] - a[0]),
                a[1] + fraction * (b[1] - a[1]),
            )

            if not self.is_free(point):
                return False

        return True

    def _smooth_path(self, points: List[Point]) -> List[Point]:
        """Remove unnecessary grid turns while preserving clearance."""
        if len(points) <= 2:
            return points

        result = [points[0]]
        current = 0

        while current < len(points) - 1:
            farthest = current + 1

            for candidate in range(current + 2, len(points)):
                if self._segment_is_clear(
                    points[current],
                    points[candidate],
                ):
                    farthest = candidate
                else:
                    break

            result.append(points[farthest])
            current = farthest

        return result

    def plan(
        self,
        start: Point,
        goal: Point,
    ) -> Optional[List[Point]]:
        """
        Return smoothed world-coordinate waypoints.

        The returned list excludes the start and includes the exact goal.
        Returns None if either endpoint is blocked or no route exists.
        """
        start = (float(start[0]), float(start[1]))
        goal = (float(goal[0]), float(goal[1]))

        if not self.is_free(start):
            return None

        if not self.is_free(goal):
            return None

        start_cell = self._to_cell(start)
        goal_cell = self._to_cell(goal)

        if start_cell == goal_cell:
            return [goal]

        open_set = []
        heapq.heappush(
            open_set,
            (self._heuristic(start_cell, goal_cell),
             0.0, start_cell),
        )

        came_from = {}
        g_score = {start_cell: 0.0}
        closed = set()

        while open_set:
            _, current_g, current = heapq.heappop(open_set)

            if current in closed:
                continue

            if current_g > g_score.get(current, float("inf")):
                continue

            if current == goal_cell:
                cells = [current]

                while current in came_from:
                    current = came_from[current]
                    cells.append(current)

                cells.reverse()

                raw_path = [start]
                raw_path.extend(
                    self._to_world(cell) for cell in cells[1:]
                )
                raw_path.append(goal)

                smoothed = self._smooth_path(raw_path)

                # Always preserve the exact requested final destination.
                smoothed[-1] = goal

                return smoothed[1:]

            closed.add(current)

            for neighbor, move_cost in self._neighbors(current):
                if neighbor in closed:
                    continue

                tentative = current_g + move_cost

                if tentative < g_score.get(
                    neighbor, float("inf")
                ):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative

                    priority = (
                        tentative
                        + self._heuristic(neighbor, goal_cell)
                    )

                    heapq.heappush(
                        open_set,
                        (priority, tentative, neighbor),
                    )

        return None
