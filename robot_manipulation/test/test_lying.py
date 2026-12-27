"""Which face of an item lies on top."""
from robot_manipulation.vacuum_pick import lying


def test_lying():
    size = (0.13, 0.10, 0.11)
    assert lying(size, (0.128, 0.101), 0.111) == (0.13, 0.10, 0.11)
    assert lying(size, (0.131, 0.112), 0.099) == (0.13, 0.11, 0.10)
    assert lying((0.11, 0.064, 0.03), (0.065, 0.031), 0.11) == (0.064, 0.03, 0.11)
    assert lying((0.12, 0.10, 0.09), (0.108, 0.098), 0.090) == (0.12, 0.10, 0.09)     # cut off in the picture
