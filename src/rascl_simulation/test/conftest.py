"""Make the packages importable without a ROS workspace."""
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(SRC / name) for name in (
    'rascl_simulation', 'rascl_vision', 'rascl_wp3_ss26_group2')]
