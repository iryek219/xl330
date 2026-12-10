import numpy as np

# Experimental measurements
N = np.array([2, 8, 12, 18], dtype=float)

measured_ms = np.array([
    30.99,
    101.82,
    149.05,
    219.0,
])

BAUD_RATE = 57600

# Nominal UART transmission time
wire_ms = (42 + 59 * N) * 10_000 / BAUD_RATE

# Isolate residual communication overhead
overhead_ms = measured_ms - wire_ms

# Design matrix
X = np.column_stack([
    np.full_like(N, 3),
    3 * (N - 1),
])

# Least-squares parameter estimation
params, residuals, rank, singular_values = np.linalg.lstsq(
    X,
    overhead_ms,
    rcond=None,
)

d, g = params

# Predict batch duration
predicted_ms = wire_ms + X @ params

print(f"Initial group overhead: {d * 1000:.3f} us")
print(f"Inter-response overhead: {g * 1000:.3f} us")

print("\nPredicted batch duration:")
print(predicted_ms)

print("\nPrediction residuals:")
print(measured_ms - predicted_ms)