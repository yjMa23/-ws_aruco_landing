# Building and verifying explicit scratch placement

Read OBSERVED_STATIC_SCRATCH_STORAGE.md first. Use the existing Python3 standard library. The implementation changes only storage_budget.py, acceptance_admission.py and their storage/routing tests. Runner separately consumes the hashed scratch_root and uses it for all temporary/IPC environment values; no Source/C++ rebuild is required.

The preflight creates an exclusive short existing canonical child of its authorized evidence_root and adds scratch_root. Retain persistent_cap_bytes=112*1024**3, scratch_cap_bytes=free_floor_bytes=2*1024**3. Supply scratch_root to StorageBudget from the same validated config and propagate it through budget_for_case. The new recovery controller charges the remaining shared scratch reserve only to the scratch filesystem and measures actual free bytes on both devices. Do not infer admission from this module test.

Run from src/aruco_precision_landing_cpp/test/contact_observed_static_offline with TMPDIR=/dev/shm and PYTHONDONTWRITEBYTECODE=1:

    python3 -B -m unittest test_storage_budget test_recovery_storage_routing test_external_evidence test_review_boundaries -v
    python3 -B -m unittest discover -s . -p 'test_*.py'

Tests must preserve the old default schema and96GiB behavior and existing112GiB routing, prove one total2GiB split-scratch cap, count old/new bytes exactly once, select the actual filesystem for free checks, reject symlinks/third roots/unauthorized command or environment, and exercise runner use through the original public APIs. Real Source/Reader and actual full/strict runs require a separately reviewed fresh thin plan and current real headroom. Keep all old failed controllers and359 receipt unchanged.

## Nested-root authorization boundary
The new scratch_root field must also lie outside run_root. A nested evidence_root remains permitted by the old no-field contract, but cannot authorize a new scratch directory inside ROOT: that would select the legacy custom-root classifier and omit old ROOT/scratch from the shared cap. Reject only this new-field combination; preserve legacy custom scratch/default behavior.
