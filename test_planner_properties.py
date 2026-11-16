"""Deterministic generated tests for planner safety and shortest-path behavior."""

from __future__ import annotations

from collections import deque
import random
import unittest

from warehouse_astar_sim import (
    MovingObstacle,
    PlannerFailure,
    PlannerSuccess,
    Point,
    State,
    plan_warehouse,
)


def _position_at(route: tuple[Point, ...], time_step: int) -> Point:
    return route[time_step % len(route)]


def _is_safe_after_arrival(
    point: Point,
    arrival_time: int,
    movers: list[MovingObstacle],
) -> bool:
    joint_period = 1
    for mover in movers:
        joint_period = joint_period * len(mover.route) // _gcd(
            joint_period, len(mover.route)
        )
    return all(
        point != mover.position_at(time_step)
        for time_step in range(arrival_time, arrival_time + joint_period)
        for mover in movers
    )


def _gcd(left: int, right: int) -> int:
    while right:
        left, right = right, left % right
    return left


def _reference_shortest_length(
    start: Point,
    goal: Point,
    obstacles: set[Point],
    movers: list[MovingObstacle],
    width: int,
    height: int,
    horizon: int,
) -> int | None:
    """Use plain BFS, not A* ordering, as an oracle for these small worlds."""
    if any(mover.position_at(0) == start for mover in movers):
        return None

    queue = deque([(start, 0, 0)])
    visited = {(start, 0)}
    while queue:
        point, time_step, distance = queue.popleft()
        if point == goal and _is_safe_after_arrival(point, time_step, movers):
            return distance
        if time_step >= horizon:
            continue

        x, y = point
        next_time = time_step + 1
        for next_point in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1), point):
            nx, ny = next_point
            if not (0 <= nx < width and 0 <= ny < height):
                continue
            if next_point in obstacles:
                continue

            collision = False
            for mover in movers:
                mover_now = mover.position_at(time_step)
                mover_next = mover.position_at(next_time)
                if next_point == mover_next or (
                    point == mover_next and next_point == mover_now
                ):
                    collision = True
                    break
            state = (next_point, next_time)
            if not collision and state not in visited:
                visited.add(state)
                queue.append((next_point, next_time, distance + 1))
    return None


def _generated_world(seed: int):
    rng = random.Random(seed)
    width = rng.randint(3, 7)
    height = rng.randint(3, 7)
    all_points = [(x, y) for y in range(height) for x in range(width)]
    obstacles = {
        point for point in all_points if rng.random() < 0.22
    }
    free_points = [point for point in all_points if point not in obstacles]
    start, goal = rng.sample(free_points, 2)

    movers: list[MovingObstacle] = []
    if rng.random() < 0.65:
        adjacent_pairs = [
            (point, neighbor)
            for point in free_points
            if point != start
            for neighbor in free_points
            if abs(point[0] - neighbor[0]) + abs(point[1] - neighbor[1]) == 1
        ]
        if adjacent_pairs:
            route = rng.choice(adjacent_pairs)
            movers.append(MovingObstacle(name="generated-patrol", route=route))

    horizon = width * height + 8
    return width, height, start, goal, obstacles, movers, horizon


def _assert_safe_success(
    test: unittest.TestCase,
    result: PlannerSuccess,
    start: Point,
    goal: Point,
    obstacles: set[Point],
    movers: list[MovingObstacle],
    width: int,
    height: int,
) -> None:
    path: list[State] = result.path
    test.assertTrue(path)
    test.assertEqual(path[0], (start, 0))
    test.assertEqual(path[-1][0], goal)
    test.assertGreater(result.expanded_nodes, 0)

    for point, time_step in path:
        test.assertTrue(0 <= point[0] < width and 0 <= point[1] < height)
        test.assertNotIn(point, obstacles)
        test.assertFalse(any(point == mover.position_at(time_step) for mover in movers))

    for (previous, previous_time), (current, current_time) in zip(path, path[1:]):
        test.assertEqual(current_time, previous_time + 1)
        test.assertLessEqual(
            abs(current[0] - previous[0]) + abs(current[1] - previous[1]), 1
        )
        for mover in movers:
            mover_before = mover.position_at(previous_time)
            mover_after = mover.position_at(current_time)
            test.assertFalse(
                previous == mover_after and current == mover_before,
                "robot and moving obstacle swapped edges",
            )

    test.assertTrue(_is_safe_after_arrival(path[-1][0], path[-1][1], movers))


class GeneratedPlannerPropertyTest(unittest.TestCase):
    def test_seeded_worlds_match_bfs_oracle_and_preserve_safety(self):
        checked_worlds = 128
        for case_index in range(checked_worlds):
            seed = 20261116 + case_index
            with self.subTest(seed=seed):
                width, height, start, goal, obstacles, movers, horizon = (
                    _generated_world(seed)
                )
                expected_length = _reference_shortest_length(
                    start,
                    goal,
                    obstacles,
                    movers,
                    width,
                    height,
                    horizon,
                )
                actual = plan_warehouse(
                    start,
                    goal,
                    obstacles,
                    movers,
                    grid_width=width,
                    grid_height=height,
                    max_planning_time=horizon,
                )
                repeated = plan_warehouse(
                    start,
                    goal,
                    obstacles,
                    movers,
                    grid_width=width,
                    grid_height=height,
                    max_planning_time=horizon,
                )
                self.assertEqual(actual, repeated)

                if expected_length is None:
                    self.assertIsInstance(actual, PlannerFailure)
                    self.assertEqual(actual.code, "no-safe-path")
                else:
                    self.assertIsInstance(actual, PlannerSuccess)
                    self.assertEqual(len(actual.path) - 1, expected_length)
                    _assert_safe_success(
                        self,
                        actual,
                        start,
                        goal,
                        obstacles,
                        movers,
                        width,
                        height,
                    )


if __name__ == "__main__":
    unittest.main()
