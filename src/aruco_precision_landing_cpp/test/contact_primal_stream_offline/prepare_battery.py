"""Extract fixed, complete physical cases; no QR, LP, GT or source execution."""
import argparse
import hashlib
import json
import lzma
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[4]
SELECTED = (0, 1, 78, 96, 107, 268)
CAPTURE = ROOT / 'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
FRAMES = ROOT / 'build/contact_direction_matched_support_probe_20261019/inputs/frames194.json'
MODELS = ROOT / 'build/contact_direction_matched_support_20261023/models.jsonl.xz'
EXPECTED = {CAPTURE: '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971',
            FRAMES: '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade',
            MODELS: 'ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8'}


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1048576), b''):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with path.open('x') as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write('\n')
        output.flush()
        os.fsync(output.fileno())


def same_model(case, model):
    for name in ['key', 'frame_id', 'rhs_revision', 'samples', 'matrix_sha256', 'spec', 'problem']:
        if case[name] != model[name]:
            raise ValueError('original complete model differs: ' + name)


def select_screen(cases, models):
    selected = {}
    for case in cases:
        if case['kind'] != 'state_193':
            continue
        index = case['model_index']
        if index in SELECTED:
            if index in selected:
                raise ValueError('duplicate selected model')
            same_model(case, models[index])
            if len(case['queries']) != 20:
                raise ValueError('incomplete selected directions')
            selected[index] = case
    if set(selected) != set(SELECTED):
        raise ValueError('incomplete fixed six models')
    for identifier, index in enumerate(SELECTED):
        case = dict(selected[index], original_case_id=selected[index]['id'], id=identifier)
        yield case


def prepare(run, binary):
    begin = time.monotonic()
    for path, digest in EXPECTED.items():
        if sha(path) != digest:
            raise ValueError('original input SHA differs: ' + str(path))
    destination = run / 'inputs'
    destination.mkdir()
    before = dict(binary=str(binary), binary_sha256=sha(binary), argv=[str(binary), str(FRAMES)],
                  input_sha256={str(p.relative_to(ROOT)): v for p, v in EXPECTED.items()},
                  observer_sha256=sha(Path(__file__).with_name('battery_rows.cpp')),
                  rebuild_source_sha256=sha(ROOT / 'src/aruco_precision_landing_cpp/test/contact_direction_support_offline/rebuild_rows.cpp'),
                  no_QR_LP_GT=True,
                  unpublished_contract='If no cap/product event precedes a current proof, complete current b is unchanged; still extract required +/-e2,e3 with explicit inferred provenance, never old lambda/point.')
    save(run / 'preparation_before_execution.json', before)
    raw = destination / 'battery.jsonl'
    diagnostic = run / 'rebuild_model_regression.jsonl'
    with raw.open('xb') as out, diagnostic.open('xb') as err:
        child = subprocess.Popen(before['argv'], stdin=subprocess.PIPE, stdout=out, stderr=err)
        failure = None
        try:
            with lzma.open(CAPTURE, 'rb') as source:
                for block in iter(lambda: source.read(1048576), b''):
                    child.stdin.write(block)
        except BaseException as error:
            failure = repr(error)
        finally:
            try:
                child.stdin.close()
            except OSError as error:
                failure = (failure + '; ' if failure else '') + repr(error)
        code = child.wait()
        for stored in (out, err):
            stored.flush()
            os.fsync(stored.fileno())
    save(run / 'preparation_child_exit.json', dict(exit_code=code, failure=failure,
         battery_sha256=sha(raw), diagnostic_sha256=sha(diagnostic), wall_s=time.monotonic()-begin))
    if code != 0 or failure:
        raise RuntimeError('preparation failed; all prefixes retained')
    with lzma.open(MODELS, 'rt') as source:
        models = {m['index']: m for line in source if (m := json.loads(line))['record'] == 'model'}
    actual_models = {}
    with diagnostic.open() as source:
        for line in source:
            value = json.loads(line)
            if value['record'] == 'model':
                index = value['index']
                if index in actual_models:
                    raise ValueError('duplicate rebuilt original model')
                actual_models[index] = value
    if set(actual_models) != set(models) or len(models) != 275:
        raise ValueError('old default model regression incomplete')
    for index, model in actual_models.items():
        if model != models[index]:
            raise ValueError('old default model numerical output differs')
    counts, inferred, state193 = {}, [], []
    with raw.open() as source:
        for line in source:
            case = json.loads(line)
            if case['record'] == 'battery_preparation_summary':
                summary = case
                continue
            counts[case['kind']] = counts.get(case['kind'], 0) + 1
            if case['kind'] == 'state_193':
                same_model(case, models[case['model_index']])
                state193.append(case)
            if case['provenance']['inferred_unpublished_contract']:
                inferred.append(dict(id=case['id'], key=case['key'], source_line=case['provenance']['source_line']))
    if summary['cases'] != 2182 or summary['queries'] != 15340 or summary['phase_cases'] != 1088:
        raise ValueError('fixed battery count differs')
    screen = destination / 'screen.jsonl'
    with screen.open('x') as output:
        for case in select_screen(state193, models):
            output.write(json.dumps(case, separators=(',', ':'), allow_nan=False)+'\n')
        output.write(json.dumps(dict(record='battery_preparation_summary', cases=6, queries=120, phase_cases=0))+'\n')
        output.flush()
        os.fsync(output.fileno())
    save(run / 'preparation_receipt.json', dict(pass_=True, cases=2182, phase_cases=1088, queries=15340,
         counts=counts, inferred_unpublished_contract=inferred, original275_models_literal_values_identical=True,
         all_state193_complete_problems_identical=True, no_QR_LP_GT=True,
         input_sha256={str(p.relative_to(ROOT)): v for p, v in EXPECTED.items()},
         battery_sha256=sha(raw), screen_sha256=sha(screen), script_sha256=sha(Path(__file__)),
         wall_s=time.monotonic()-begin, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    print(json.dumps(dict(cases=2182, phase_cases=1088, queries=15340, screen_queries=120,
                          inferred_unpublished=len(inferred), wall_s=time.monotonic()-begin)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--binary', type=Path, required=True)
    args = parser.parse_args()
    prepare(args.run.resolve(), args.binary.resolve())
