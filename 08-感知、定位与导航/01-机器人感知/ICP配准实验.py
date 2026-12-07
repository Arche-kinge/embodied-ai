"""2D point-to-point ICP on deterministic synthetic point sets."""
import numpy as np


def rotation(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def register(source, target, gate=0.55, iterations=40):
    r, t = np.eye(2), np.zeros(2)
    for _ in range(iterations):
        moved = source @ r.T + t
        d2 = np.sum((moved[:, None, :] - target[None, :, :]) ** 2, axis=2)
        indices = d2.argmin(axis=1)
        valid = d2[np.arange(len(source)), indices] <= gate ** 2
        a, b = moved[valid], target[indices[valid]]
        if len(a) < 3 or len(np.unique(indices[valid])) < 3:
            raise ValueError("too few correspondences")
        am, bm = a.mean(axis=0), b.mean(axis=0)
        left, singular, right_t = np.linalg.svd((a - am).T @ (b - bm))
        if singular[0] <= 1e-12 or singular[1] <= 1e-4 * singular[0]:
            raise ValueError("weak geometry under this lab's acceptance rule")
        sign = np.linalg.det(right_t.T @ left.T)
        dr = right_t.T @ np.diag([1, sign]) @ left.T
        dt = bm - dr @ am
        r, t = dr @ r, dr @ t + dt
        if np.linalg.norm(dr - np.eye(2)) + np.linalg.norm(dt) < 1e-10:
            break
    moved = source @ r.T + t
    nearest = np.min(np.sum((moved[:, None, :] - target[None, :, :]) ** 2, axis=2), axis=1)
    inliers = nearest <= gate ** 2
    if not np.any(inliers):
        raise ValueError("no final inliers")
    return r, t, np.sqrt(np.mean(nearest[inliers])), np.mean(inliers)


if __name__ == "__main__":
    source = np.array([[0, 0], [1, 0], [2, 0], [2, 1], [2, 2], [0, 1.2], [-0.8, 1.6]])
    expected_r, expected_t = rotation(0.12), np.array([0.20, -0.12])
    target = source @ expected_r.T + expected_t
    r, t, rmse, coverage = register(source, target)
    assert np.allclose(r, expected_r, atol=1e-8)
    assert np.allclose(t, expected_t, atol=1e-8) and coverage == 1
    assert rmse < 1e-8 and abs(np.linalg.det(r) - 1) < 1e-8
    print(f"angle={np.arctan2(r[1,0], r[0,0]):.3f} rad translation={t} "
          f"inlier_RMSE={rmse:.2e} m coverage={coverage:.0%}")
    line = np.array([[0., 0.], [1., 0.], [2., 0.], [3., 0.]])
    cases = [(line, line, "weak geometry"),
             (source, target + np.array([10., 0.]), "too few correspondences")]
    for a, b, reason in cases:
        try:
            register(a, b)
        except ValueError as exc:
            assert reason in str(exc)
            print(f"Rejected: {exc}")
        else:
            raise AssertionError(f"Expected rejection: {reason}")

