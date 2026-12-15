"""Measured-pose feedback for the geometric Go2 executor."""
import math

import numpy as np


def heading_error(current, desired):
    return (desired - current + 180) % 360 - 180


def bearing(delta):
    return math.degrees(math.atan2(delta[0], -delta[2]))


def follow_path(robot, path, goal, radius, budget):
    index = 1
    best = math.inf
    stale = 0
    for _ in range(budget):
        if robot.distance(goal) <= radius:
            break
        while index < len(path) - 1 and robot.distance(path[index]) < 0.23:
            index += 1
            best, stale = math.inf, 0
        point = path[min(index, len(path) - 1)]
        distance = robot.distance(point)
        error = math.radians(heading_error(robot.heading, bearing(point - robot.position)))
        forward = min(0.65, distance * 1.2) * max(0.0, math.cos(error)) ** 4
        robot.drive([forward, 0, np.clip(-error * 1.8, -1, 1)])
        cost = distance + abs(error) * 0.3
        if cost < best - 0.02:
            best, stale = cost, 0
        else:
            stale += 1
            if stale >= 15:
                return "blocked"
    return "reached" if robot.distance(goal) <= radius else "en_route"
