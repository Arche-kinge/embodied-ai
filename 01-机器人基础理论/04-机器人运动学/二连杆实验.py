from math import acos, atan2, cos, hypot, pi, sin


def forward(q1, q2, a=1.0, b=0.8):
    return a*cos(q1)+b*cos(q1+q2), a*sin(q1)+b*sin(q1+q2)


def inverse(x, y, a=1.0, b=0.8, tolerance=1e-12):
    if a <= 0 or b <= 0:
        raise ValueError("Link lengths must be positive")
    radius = hypot(x, y)
    if a == b and radius == 0:
        raise ValueError("At the origin, infinitely many shoulder angles are possible")
    c = (radius**2-a**2-b**2)/(2*a*b)
    if c < -1-tolerance or c > 1+tolerance:
        return []
    bend = acos(max(-1.0, min(1.0, c)))
    bends = [bend] if bend in (0, pi) else [bend, -bend]
    solutions = []
    for q2 in bends:
        q1 = atan2(y, x)-atan2(b*sin(q2), a+b*cos(q2))
        solutions.append(((q1+pi) % (2*pi)-pi, q2))
    return solutions


if __name__ == "__main__":
    x, y = 1.0, 0.6
    solutions = inverse(x, y)
    assert len(solutions) == 2
    for q1, q2 in solutions:
        px, py = forward(q1, q2)
        assert hypot(px-x, py-y) < 1e-10
        print(f"q=({q1:.4f}, {q2:.4f}) rad; det(J)={0.8*sin(q2):+.4f}")
    valid = [q for q in solutions if -pi <= q[0] <= pi and 0 <= q[1] <= pi]
    assert len(valid) == 1
    assert inverse(2, 0) == [] and inverse(0.1, 0) == []
    for boundary in (0.2, 1.8):
        (q1, q2), = inverse(boundary, 0)
        px, py = forward(q1, q2)
        assert hypot(px-boundary, py) < 1e-10
        assert abs(0.8*sin(q2)) < 1e-10
    try:
        inverse(0, 0, 1, 1)
    except ValueError:
        pass
    else:
        raise AssertionError("expected the infinite-solution case")
    print("FK/IK, joint limits, workspace and singular cases passed")

