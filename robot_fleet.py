"""RoboFleet — autonomous warehouse robot fleet simulator.

Core robotics algorithms implemented from scratch with zero dependencies:
A* path planning, PID motion control, battery-aware task allocation,
dynamic obstacle replanning, and multi-robot step simulation.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

Point = tuple[int, int]


def astar(start: Point, goal: Point, obstacles: set[Point],
          width: int, height: int) -> list[Point]:
    """Return the shortest 4-connected path from start to goal, or []."""
    if start == goal:
        return [start]
    if goal in obstacles:
        return []
    open_heap: list[tuple[float, int, Point]] = []
    counter = 0
    heapq.heappush(open_heap, (0.0, counter, start))
    came_from: dict[Point, Point | None] = {start: None}
    cost = {start: 0.0}

    def heuristic(p: Point) -> float:
        return abs(p[0] - goal[0]) + abs(p[1] - goal[1])

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current == goal:
            path = []
            node: Point | None = current
            while node is not None:
                path.append(node)
                node = came_from[node]
            return path[::-1]
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (current[0] + dx, current[1] + dy)
            if not (0 <= nxt[0] < width and 0 <= nxt[1] < height):
                continue
            if nxt in obstacles:
                continue
            new_cost = cost[current] + 1.0
            if nxt not in cost or new_cost < cost[nxt]:
                cost[nxt] = new_cost
                came_from[nxt] = current
                counter += 1
                heapq.heappush(open_heap, (new_cost + heuristic(nxt), counter, nxt))
    return []


class PIDController:
    """Discrete PID controller used for smooth robot velocity control."""

    def __init__(self, kp: float = 1.2, ki: float = 0.05, kd: float = 0.25):
        self.kp, self.ki, self.kd = kp, ki, kd
        self._integral = 0.0
        self._prev_error: float | None = None

    def update(self, error: float, dt: float = 0.1) -> float:
        self._integral += error * dt
        derivative = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        self._prev_error = error
        return self.kp * error + self.ki * self._integral + self.kd * derivative

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None


@dataclass
class Task:
    task_id: int
    pickup: Point
    dropoff: Point
    status: str = "pending"  # pending | assigned | picked | done | failed


@dataclass
class Robot:
    robot_id: int
    pos: Point
    battery: float = 100.0
    path: list[Point] = field(default_factory=list)
    task: Task | None = None
    carrying: bool = False
    distance_travelled: int = 0
    pid: PIDController = field(default_factory=PIDController)

    @property
    def idle(self) -> bool:
        return self.task is None


class FleetManager:
    """Coordinates a fleet of warehouse robots on a grid map."""

    LOW_BATTERY = 20.0
    BATTERY_PER_STEP = 0.4

    def __init__(self, width: int = 24, height: int = 16,
                 obstacles: set[Point] | None = None):
        self.width, self.height = width, height
        self.obstacles: set[Point] = set(obstacles or set())
        self.robots: list[Robot] = []
        self.tasks: list[Task] = []
        self.tick = 0
        self.completed = 0

    def add_robot(self, pos: Point) -> Robot:
        robot = Robot(robot_id=len(self.robots) + 1, pos=pos)
        self.robots.append(robot)
        return robot

    def add_task(self, pickup: Point, dropoff: Point) -> Task:
        task = Task(task_id=len(self.tasks) + 1, pickup=pickup, dropoff=dropoff)
        self.tasks.append(task)
        return task

    def add_obstacle(self, point: Point) -> None:
        """Add a dynamic obstacle; affected robots replan on the next step."""
        self.obstacles.add(point)

    def _plan(self, robot: Robot, goal: Point) -> bool:
        path = astar(robot.pos, goal, self.obstacles, self.width, self.height)
        if not path:
            return False
        robot.path = path[1:]  # drop current cell
        robot.pid.reset()
        return True

    def assign_tasks(self) -> None:
        """Battery-aware nearest-robot task allocation."""
        for task in self.tasks:
            if task.status != "pending":
                continue
            candidates = [r for r in self.robots
                          if r.idle and r.battery > self.LOW_BATTERY]
            if not candidates:
                return
            best = min(candidates,
                       key=lambda r: math.dist(r.pos, task.pickup) - r.battery * 0.02)
            if self._plan(best, task.pickup):
                best.task = task
                task.status = "assigned"

    def step(self) -> None:
        self.tick += 1
        self.assign_tasks()
        occupied = {r.pos for r in self.robots}
        for robot in self.robots:
            if robot.task is None:
                continue
            goal = robot.task.dropoff if robot.carrying else robot.task.pickup
            # Dynamic obstacle on the planned route -> replan.
            if robot.path and robot.path[0] in self.obstacles:
                if not self._plan(robot, goal):
                    robot.task.status = "failed"
                    robot.task, robot.path = None, []
                    continue
            if not robot.path:
                self._arrive(robot)
                continue
            nxt = robot.path[0]
            if nxt in occupied and nxt != robot.pos:
                continue  # simple collision avoidance: wait one tick
            # PID-smoothed speed is modelled as battery efficiency.
            speed = robot.pid.update(1.0)
            robot.battery = max(0.0, robot.battery -
                                self.BATTERY_PER_STEP / max(0.5, min(1.5, speed)))
            occupied.discard(robot.pos)
            robot.pos = nxt
            occupied.add(nxt)
            robot.path.pop(0)
            robot.distance_travelled += 1
            if not robot.path:
                self._arrive(robot)

    def _arrive(self, robot: Robot) -> None:
        assert robot.task is not None
        if not robot.carrying:
            robot.carrying = True
            robot.task.status = "picked"
            if not self._plan(robot, robot.task.dropoff):
                robot.task.status = "failed"
                robot.task, robot.carrying = None, False
        else:
            robot.task.status = "done"
            robot.task, robot.carrying = None, False
            self.completed += 1

    def run_until_done(self, max_ticks: int = 2000) -> dict:
        while self.tick < max_ticks:
            if all(t.status in ("done", "failed") for t in self.tasks) and self.tasks:
                break
            self.step()
        return self.report()

    def report(self) -> dict:
        return {
            "ticks": self.tick,
            "tasks_completed": self.completed,
            "tasks_total": len(self.tasks),
            "total_distance": sum(r.distance_travelled for r in self.robots),
            "robots": [{"id": r.robot_id, "pos": r.pos,
                        "battery": round(r.battery, 1),
                        "distance": r.distance_travelled} for r in self.robots],
        }


def warehouse_obstacles() -> set[Point]:
    """Shelf aisles for the default 24x16 warehouse."""
    obstacles: set[Point] = set()
    for x in (4, 5, 10, 11, 16, 17):
        for y in range(2, 13):
            if y not in (7,):
                obstacles.add((x, y))
    return obstacles


def demo() -> dict:
    fleet = FleetManager(obstacles=warehouse_obstacles())
    for pos in [(1, 1), (1, 14), (22, 1), (22, 14)]:
        fleet.add_robot(pos)
    fleet.add_task((3, 3), (21, 12))
    fleet.add_task((8, 12), (2, 2))
    fleet.add_task((14, 4), (20, 14))
    fleet.add_task((20, 8), (3, 13))
    report = fleet.run_until_done()
    print("RoboFleet demo report:")
    for key, value in report.items():
        print(f"  {key}: {value}")
    return report


if __name__ == "__main__":
    demo()
