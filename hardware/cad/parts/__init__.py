"""The printed parts. Importing this package fills registry.PARTS."""

from parts import coupons, fork, tray, tube_group, turntable  # noqa: F401
from registry import PARTS

__all__ = ["PARTS"]
