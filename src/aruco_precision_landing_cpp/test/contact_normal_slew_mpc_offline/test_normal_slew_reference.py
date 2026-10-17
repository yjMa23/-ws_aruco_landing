"""以原ACK、17位原始QP检查独立数学实现及四种损坏输入的拒绝。"""
import argparse
import copy
import hashlib
import importlib.util
import json
from pathlib import Path


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frozen', type=Path, required=True)
    parser.add_argument('--unit-case', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); assert not args.output.exists()
    here = Path(__file__).resolve().parent
    reference = load('normal_math', here/'normal_slew_reference.py')
    original = load('actual_math', here.parent/'contact_actual_contact_offline/test_actual_contact_reference.py')
    physics = load('physical_math', here.parent/'contact_postcapture_offline/test_postcapture_reference.py')
    frozen = json.loads(args.frozen.read_text()); feedback = copy.deepcopy(frozen['ack'])
    data = frozen['inputs']['geometric_actual']; capture = feedback['time']-.020
    evidence = next(json.loads(line) for line in (args.unit_case/'actual.log').read_text().splitlines()
                    if line.startswith('{"kind":"NORMAL_SLEW_REQUEST"'))
    feedback['requested'], feedback['governed'] = evidence['requested'], evidence['governed']
    auditor = reference.Auditor(data['physical'], capture, physics.rotation, original.governed)
    auditor.verify(evidence, feedback)
    fixed = json.loads((args.unit_case/'fixed_midpoint_qp.jsonl').read_text())
    auditor.matrices(fixed, feedback['measured'], feedback['deck_p'], feedback['deck_q'], feedback['previous'], fixed['holds'])
    proof = reference.exact_farkas(fixed)
    negative = []
    for fault in ['matrix', 'prefix', 'cache', 'late_first']:
        trial = reference.Auditor(data['physical'], capture, physics.rotation, original.governed)
        bad, f = copy.deepcopy(evidence), copy.deepcopy(feedback)
        if fault == 'matrix': bad['A'][0][0] += .001
        elif fault == 'prefix': bad['window'][7]['prefix'] = []
        elif fault == 'cache':
            trial.verify(evidence, feedback); f['previous'][0] += .01
        else: f['time'] += .001; bad['time'] = f['time']
        try: trial.verify(bad, f)
        except AssertionError: negative.append(fault)
        else: raise AssertionError('failed to reject '+fault)
    result = dict(pass_=True, checks=6, QP_and_window=auditor.summary(), fixed_midpoint=proof,
                  negative_rejected=negative, reference_sha256=hashlib.sha256(Path(reference.__file__).read_bytes()).hexdigest(), GOAL='ACTIVE')
    args.output.write_text(json.dumps(result, indent=2)+'\n'); print(json.dumps(result))


if __name__ == '__main__': main()
