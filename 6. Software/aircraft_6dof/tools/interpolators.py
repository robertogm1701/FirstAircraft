import numpy as np

def fastInterp1(x, y, xq, extrapolate=False):
    """
    Fast 1-D linear interpolation.

    x  : 1-D array, strictly increasing (e.g. altitude table)
    y  : 1-D array, same length as x (e.g. density or speed of sound)
    xq : scalar or array of query points
    extrapolate : False -> clamp to end values
                  True  -> linearly extrapolate past the ends
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    xq_arr = np.asarray(xq, dtype=float)

    # Find the interval for each query point: x[i] <= xq < x[i+1]
    i = np.searchsorted(x, xq_arr, side="right") - 1
    i = np.clip(i, 0, len(x) - 2)

    x0, x1 = x[i], x[i + 1]
    y0, y1 = y[i], y[i + 1]

    t = (xq_arr - x0) / (x1 - x0)
    if not extrapolate:
        t = np.clip(t, 0.0, 1.0)

    out = y0 + t * (y1 - y0)
    return float(out) if np.ndim(xq) == 0 else out