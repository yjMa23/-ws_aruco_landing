"""Frozen exact non-computation-time source regression; no physical-time masking."""
import argparse
import importlib.util
from itertools import zip_longest
import json
import lzma
from pathlib import Path
from run_source import info, save


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'actual', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); original = a.root/'build/contact_current_state_capture_prefix_20261019'; mask = original/'reader/contact_persistent_forest_offline/replay_cold_stream.py'
    spec = importlib.util.spec_from_file_location('frozen_original_timing_mask', mask); module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    count = 0; frames = 0; tokens = 0
    with lzma.open(original/'native_raw.jsonl.xz', 'rb') as old, lzma.open(a.actual/'native_raw.jsonl.xz', 'rb') as new:
        for index, (first, second) in enumerate(zip_longest(old, new)):
            if first is None or second is None or module.TOKEN.sub(rb'\1#', first) != module.TOKEN.sub(rb'\1#', second):
                save(a.output.with_name(a.output.stem+'_mismatch.json'), dict(index=index, original=first.decode() if first else None, candidate=second.decode() if second else None)); raise ValueError('ORIGINAL_SOURCE_NON_TIMING_IDENTITY')
            count += 1; tokens += len(module.TOKEN.findall(second)); frames += b'"record":"frame"' in second
    assert frames == 194
    save(a.output, dict(pass_identity=True, records=count, frames=frames, computation_tokens=tokens, timing_keys=module.KEYS,
        mask=info(mask), original_raw=info(original/'native_raw.jsonl.xz'), candidate_raw=info(a.actual/'native_raw.jsonl.xz'),
        physical_seconds_and_H_s_not_masked=True, source_gate_pass=False, full_offline_goal_pass=False))
    print('ALL_ORIGINAL_NON_COMPUTATION_TIME_RECORDS_IDENTICAL', count, frames)


if __name__ == '__main__':
    main()
