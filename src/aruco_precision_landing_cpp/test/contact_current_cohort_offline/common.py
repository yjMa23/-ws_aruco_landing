"""Fixed original current cohort identities; runtime whitelist has no archived optimum."""
import hashlib
import importlib.util
import json
import math
from pathlib import Path

SOURCE='build/contact_row_cone_support_20261024/incremental_actual/input.json'
SOURCE_SHA='02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f'
RAW='build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
RAW_SHA='7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971'


def need(ok,why):
    if not ok:raise ValueError(why)


def module(name,path):
    s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m


def same(a,b):
    return json.dumps(a,sort_keys=True,separators=(',',':'),allow_nan=False)==json.dumps(b,sort_keys=True,separators=(',',':'),allow_nan=False)


def hashed(path,expected):
    need(hashlib.sha256(path.read_bytes()).hexdigest()==expected,'original SHA');return path


def dump(path,value):
    with path.open('x') as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')


def finite_tree(value):
    if isinstance(value,float):need(math.isfinite(value),'finite critical value')
    if isinstance(value,dict):
        for v in value.values():finite_tree(v)
    if isinstance(value,list):
        for v in value:finite_tree(v)


def cost_gate(transaction,completion):
    values=[transaction['query_delivery_ms'],transaction['startup_to_all_boot_ms'],completion['parent_including_report_fsync_ms']]
    need(all(type(v) in (int,float) and math.isfinite(v) and v>=0 for v in values),'executed finite clocks')
    delivery,startup,whole=values
    need(whole+1e-6>=startup+delivery and transaction['observation_to_publication_ms'] is None and transaction['handover_ms'] is None and transaction['command_adoption_ms'] is None,'clock scope and unexecuted clocks')
    return delivery<=25. and whole<=450.
