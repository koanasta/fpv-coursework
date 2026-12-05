import heapq
import math
import time

STRAIGHT_MOVES = [(1, 0), (-1, 0), (0, 1), (0, -1)]
DIAGONAL_MOVES = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


class PlanResult:

    def __init__(self, cells, expanded, plan_time_ms):
        self.cells = cells
        self.expanded = expanded
        self.plan_time_ms = plan_time_ms

    @property
    def found(self):
        return len(self.cells) > 0


class BasePlanner:

    def __init__(self, neighbours=8, unknown_cost=1.0):
        if neighbours not in (4, 8):
            raise ValueError("neighbours must be 4 or 8")
        self.neighbours = neighbours
        self.unknown_cost = unknown_cost

    def heuristic(self, cell, goal):
        raise NotImplementedError

    def moves(self):
        if self.neighbours == 4:
            return STRAIGHT_MOVES
        return STRAIGHT_MOVES + DIAGONAL_MOVES

    def step_cost(self, grid, cell, move):
        row, col = cell[0] + move[0], cell[1] + move[1]
        if not grid.is_free(row, col):
            return None
        if move[0] != 0 and move[1] != 0:
            if grid.is_occupied(cell[0] + move[0], cell[1]):
                return None
            if grid.is_occupied(cell[0], cell[1] + move[1]):
                return None
            cost = math.sqrt(2.0)
        else:
            cost = 1.0
        if grid.is_unknown(row, col):
            cost *= self.unknown_cost
        return cost

    def plan(self, grid, start, goal):
        started = time.perf_counter()

        if not grid.is_free(*start) or not grid.is_free(*goal):
            return PlanResult([], 0, (time.perf_counter() - started) * 1000.0)

        g_cost = {start: 0.0}
        parent = {start: None}
        closed = set()
        queue = [(self.heuristic(start, goal), 0.0, start)]
        expanded = 0

        while queue:
            _, g, cell = heapq.heappop(queue)
            if cell in closed:
                continue
            closed.add(cell)
            expanded += 1

            if cell == goal:
                break

            for move in self.moves():
                cost = self.step_cost(grid, cell, move)
                if cost is None:
                    continue
                nxt = (cell[0] + move[0], cell[1] + move[1])
                new_g = g + cost
                if new_g < g_cost.get(nxt, math.inf):
                    g_cost[nxt] = new_g
                    parent[nxt] = cell
                    heapq.heappush(queue, (new_g + self.heuristic(nxt, goal), new_g, nxt))

        plan_time_ms = (time.perf_counter() - started) * 1000.0

        if goal not in closed:
            return PlanResult([], expanded, plan_time_ms)

        cells = []
        cell = goal
        while cell is not None:
            cells.append(cell)
            cell = parent[cell]
        cells.reverse()
        return PlanResult(cells, expanded, plan_time_ms)


class DijkstraPlanner(BasePlanner):

    def heuristic(self, cell, goal):
        return 0.0


class AStarPlanner(BasePlanner):

    def __init__(self, neighbours=8, unknown_cost=1.0, weight=1.0):
        super().__init__(neighbours, unknown_cost)
        self.weight = weight

    def heuristic(self, cell, goal):
        dr = abs(cell[0] - goal[0])
        dc = abs(cell[1] - goal[1])
        if self.neighbours == 4:
            h = dr + dc
        else:
            h = (dr + dc) + (math.sqrt(2.0) - 2.0) * min(dr, dc)
        return self.weight * h


def create_planner(name, neighbours=8, unknown_cost=1.0, weight=1.0):
    if name == "dijkstra":
        return DijkstraPlanner(neighbours, unknown_cost)
    if name == "astar":
        return AStarPlanner(neighbours, unknown_cost, weight)
    raise ValueError(f"unknown planner: {name}")
