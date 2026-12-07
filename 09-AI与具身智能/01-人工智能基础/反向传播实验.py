import numpy as np


def loss_and_grad(x, y, w, v):
    h = np.tanh(x @ w)
    error = h @ v - y
    d = error / len(x)
    return float(np.mean(error ** 2) / 2), (
        x.T @ ((d @ v.T) * (1 - h ** 2)), h.T @ d
    )


if __name__ == "__main__":
    x = np.linspace(-1, 1, 41).reshape(-1, 1)
    y = np.tanh(2 * x)
    w, v = np.array([[0.3, -0.6]]), np.array([[0.2], [-0.4]])
    initial, gradients = loss_and_grad(x, y, w, v)
    eps = 1e-5
    for parameter, gradient in zip((w, v), gradients):
        numeric = np.empty_like(parameter)
        for index in np.ndindex(parameter.shape):
            original = parameter[index]
            parameter[index] = original + eps
            plus = loss_and_grad(x, y, w, v)[0]
            parameter[index] = original - eps
            minus = loss_and_grad(x, y, w, v)[0]
            parameter[index] = original
            numeric[index] = (plus - minus) / (2 * eps)
        np.testing.assert_allclose(gradient, numeric, atol=1e-8, rtol=1e-6)
    for _ in range(800):
        _, (dw, dv) = loss_and_grad(x, y, w, v)
        w -= 0.2 * dw
        v -= 0.2 * dv
    final, _ = loss_and_grad(x, y, w, v)
    assert final < 0.02 * initial
    print(f"Gradient check passed. Training loss: {initial:.6f} -> {final:.6f}")

