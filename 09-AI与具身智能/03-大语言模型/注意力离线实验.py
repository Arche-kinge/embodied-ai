import numpy as np


def attention(q, k, v, allowed=None):
    if (q.ndim != 2 or k.ndim != 2 or v.ndim != 2
            or q.shape[1] != k.shape[1] or len(k) != len(v)
            or not q.shape[1] or not len(k)):
        raise ValueError("expected compatible nonempty Q, K and V")
    scores = (q @ k.T) / np.sqrt(q.shape[1])
    if allowed is not None:
        if allowed.shape != scores.shape or allowed.dtype != np.bool_:
            raise ValueError("expected a boolean mask with the score shape")
        if not allowed.any(axis=1).all():
            raise ValueError("a query has no allowed keys")
        scores = np.where(allowed, scores, -np.inf)
    scores -= scores.max(axis=1, keepdims=True)
    weights = np.exp(scores)
    weights /= weights.sum(axis=1, keepdims=True)
    return weights @ v, weights


if __name__ == "__main__":
    y, weights = attention(np.array([[2., 0.]]), np.eye(2), np.array([[10.], [0.]]))
    expected = 10 / (1 + np.exp(-np.sqrt(2)))
    np.testing.assert_allclose(y, [[expected]])
    np.testing.assert_allclose(weights.sum(axis=1), [1])
    print(f"weights={weights[0]} read={y[0,0]:.4f}")

    inputs = np.eye(3)
    mask = np.tril(np.ones((3, 3), dtype=bool))
    values = np.arange(3, dtype=float).reshape(-1, 1)
    before, weights = attention(inputs, inputs, values, mask)
    values[-1] += 100
    after, _ = attention(inputs, inputs, values, mask)
    np.testing.assert_allclose(before[:-1], after[:-1])
    assert after[-1, 0] > before[-1, 0] and np.all(weights[~mask] == 0)
    print("causal mask: future value changes only the last output")

    mask[0, :] = False
    try:
        attention(inputs, inputs, values, mask)
    except ValueError as error:
        assert str(error) == "a query has no allowed keys"
        print("fully masked row: rejected")
    else:
        raise AssertionError("expected a fully masked row to be rejected")

