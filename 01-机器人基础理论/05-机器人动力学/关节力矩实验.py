from math import cos, isclose, pi

INERTIA = (1 / 3 + 0.5) * 0.4**2
GRAVITY = 9.81 * (1 * 0.4 / 2 + 0.5 * 0.4)
DAMPING = 0.06


def torque(q, speed, acceleration):
    return INERTIA * acceleration + DAMPING * speed + GRAVITY * cos(q)


def acceleration(q, speed, applied):
    return (applied - DAMPING * speed - GRAVITY * cos(q)) / INERTIA


if __name__ == "__main__":
    assert isclose(torque(0, 0, 0), 3.924)
    assert abs(torque(pi / 2, 0, 0)) < 1e-12
    demand = torque(0, 1, 2)
    assert isclose(acceleration(0, 1, demand), 2)
    print(f"Hold={torque(0, 0, 0):.3f} N m; moving={demand:.3f} N m")
    for ratio, expected in [(20, True), (40, False)]:
        motor_speed = ratio * 1.0
        motor_torque = demand / (0.8 * ratio)
        assert isclose(0.8 * motor_speed * motor_torque, demand)
        fits_speed = motor_speed <= 30
        assert fits_speed == expected
        print(f"ratio={ratio}, motor={motor_torque:.3f} N m at {motor_speed:.0f} rad/s, speed feasible={fits_speed}")

