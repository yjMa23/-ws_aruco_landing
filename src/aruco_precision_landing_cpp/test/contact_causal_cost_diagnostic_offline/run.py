"""One diagnostic-only causal251 run; no frontier, merge, command or new source gate."""
import argparse,importlib.util
from pathlib import Path

def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m

def load(source):
    test=source/'src/aruco_precision_landing_cpp/test';original=module('diagnostic_frozen_coordinator',test/'contact_owned_source_offline/run.py')
    import sys
    sys.path.insert(0,str(test/'contact_owned_journal_offline'));wire=module('diagnostic_original_wire',test/'contact_owned_journal_offline/journal_wire.py')
    return original,wire

def main():
    p=argparse.ArgumentParser()
    for field in ('source','actual','frames','directions','worker','merger','prefix'):p.add_argument('--'+field,type=Path,required=True)
    a=p.parse_args();original,wire=load(a.source)
    a.packet_reader=wire.packets;a.control_decoder=wire.control;a.wire_format='CPJCB001_OWNER_CAPS_RLE';original.run(a)

if __name__=='__main__':
    raise SystemExit('STOP: the one bounded causal cost diagnostic is complete; do not rerun to search timing or revive the old source')
