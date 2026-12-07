"""Offline finite-horizon speed control with exhaustive discrete search."""
from itertools import product
from math import sqrt

DT = 0.2
TAU = 0.8
MAX_CHANGE = 0.5
OPTIONS = (-1.0, -0.5, 0.0, 0.5, 1.0)
HORIZON = 4


def step(speed, command, disturbance=0.0):
    return speed + DT / TAU * (command - speed + disturbance)


def plan(speed, previous, targets):
    best_cost = float("inf")
    best_sequence = None
    for sequence in product(OPTIONS, repeat=len(targets)):
        predicted, last = speed, previous
        cost = 0.0
        for command, target in zip(sequence, targets):
            change = command - last
            if abs(change) > MAX_CHANGE:
                break
            predicted = step(predicted, command)
            cost += (predicted - target) ** 2 + 0.05 * change ** 2
            last = command
        else:
            if cost < best_cost:
                best_cost, best_sequence = cost, sequence
    if best_sequence is None:
        raise ValueError("No feasible command sequence")
    return best_sequence


def simulate(preview, disturbance):
    speed = previous = 0.0
    commands, errors = [], []
    reference = [0.0] * 10 + [0.8] * 20 + [0.0] * 15
    for k, target in enumerate(reference):
        targets = [reference[min(k + j, len(reference) - 1)] if preview
                   else target for j in range(HORIZON)]
        command = plan(speed, previous, targets)[0]
        assert command in OPTIONS and abs(command - previous) <= MAX_CHANGE
        speed = step(speed, command, disturbance if 16 <= k < 25 else 0.0)
        commands.append(command)
        errors.append(speed - target)
        previous = command
    return sqrt(sum(error ** 2 for error in errors) / len(errors)), commands


if __name__ == "__main__":
    assert abs(step(0.0, 1.0) - 0.25) < 1e-12
    assert plan(0.0, 0.0, [0.0] * HORIZON) == (0.0,) * HORIZON
    for disturbance in (0.0, -0.25):
        for preview in (False, True):
            rmse, commands = simulate(preview, disturbance)
            print(f"preview={preview} disturbance={disturbance:+.2f} "
                  f"RMSE={rmse:.4f} m/s commands[7:12]={commands[7:12]}")

