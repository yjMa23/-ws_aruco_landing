"""Existing independent readers and generic exact elimination; no producer or LP entry."""
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_global_position_publication_offline'))
    import verify_position as prior
    from run_publication import dump
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_bernstein_support_offline'))
    from independent_kernel import solve
finally:
    sys.path[:]=_saved
old=prior.old
physical=prior.physical
need=old.need
