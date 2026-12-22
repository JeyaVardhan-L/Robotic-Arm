"""Hypothesis strategies shared by the tests."""

import numpy as np
from hypothesis import strategies as st

from armkit import Arm


def joint_values(arm: Arm) -> st.SearchStrategy[np.ndarray]:
    bounds = zip(arm.lower, arm.upper, strict=True)
    return st.tuples(*(st.floats(float(lo), float(hi)) for lo, hi in bounds)).map(np.array)
