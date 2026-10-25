"""Exact ns gates, clock ownership, failures and boundary inclusions."""
from copy import deepcopy
import unittest
from verify_publication import cost_gates


def fixture():
    timing=dict(record='timing',dom_ns=1000000,core_ns=25000000,internal_ns=26000000,dom_ms=1.,core_inclusive_ms=25.,internal_inclusive_ms=26.)
    runner=dict(exit=0,failure=None,subprocess_executed=True,subprocess_through_fsync_ns=400000000,subprocess_through_fsync_ms=400.)
    launcher=dict(exit=0,launcher_total_ns=450000000,launcher_total_ms=450.)
    summary=dict(joined_ns=20000000,joined_ms=20.);clocks=[];owners=[];assignments=[]
    for i in range(12):
        clocks.append(dict(id=i,axis=i//2,owner=i%2,complete=True,begin_ns=1000000,finish_ns=11290698,begin_ms=1.,finish_ms=11.290698));owners.append(dict(begin_ns=1000000));assignments.append(dict(axis=i//2,owner=i%2))
    return [timing,runner,launcher,summary,clocks,assignments,owners,60]


class Clocks(unittest.TestCase):
    def test_exact_original_cost_boundaries_are_inclusive(self):
        gates,_=cost_gates(*fixture());self.assertTrue(all(gates.values()))

    def test_single_nanosecond_or_native_beyond_original_gate_fails(self):
        for kind in ('core','parent','owner','native'):
            args=fixture()
            if kind=='core':args[0].update(core_ns=25000001,internal_ns=26000001,core_inclusive_ms=25.000001,internal_inclusive_ms=26.000001)
            if kind=='parent':args[2].update(launcher_total_ns=450000001,launcher_total_ms=450.000001)
            if kind=='owner':args[4][0].update(finish_ns=11290699,finish_ms=11.290699)
            if kind=='native':args[7]=61
            gates,_=cost_gates(*args);self.assertFalse(gates[kind])

    def test_missing_reordered_rewound_and_wrong_owner_clock_fail(self):
        for kind in ('missing','order','rewind','owner','start','float'):
            args=fixture()
            if kind=='missing':args[4].pop()
            if kind=='order':args[4].reverse()
            if kind=='rewind':args[4][0]['finish_ns']=0
            if kind=='owner':args[4][0]['owner']=2
            if kind=='start':args[6][0]['begin_ns']=0
            if kind=='float':args[0]['core_ns']=25000000.
            with self.assertRaises(ValueError,msg=kind):cost_gates(*args)

    def test_failed_timeout_unexecuted_and_hidden_output_cost_fail(self):
        for kind in ('exit','timeout','notrun','scope','rounding'):
            args=fixture()
            if kind=='exit':args[1]['exit']=-9
            if kind=='timeout':args[1]['failure']='TIMEOUT'
            if kind=='notrun':args[1]['subprocess_executed']=False
            if kind=='scope':args[1]['subprocess_through_fsync_ns']=1000000
            if kind=='rounding':args[0]['core_inclusive_ms']=24.
            with self.assertRaises(ValueError,msg=kind):cost_gates(*args)
