"""Fail-closed source framing; fixtures grant no production qualification."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import verify_source as source
import test_physical_forecast_reference as fixtures


class PhysicalFramingTest(unittest.TestCase):
    def setUp(self):
        fixture=fixtures.CompletePointEvidenceTest();fixture.setUp()
        self.fixture=fixture;self.temporary=tempfile.TemporaryDirectory();self.addCleanup(self.temporary.cleanup)
        self.directory=Path(self.temporary.name)
        (self.directory/'input.json').write_text(json.dumps(fixture.data))
        self.verifier=source.SourceVerifier();self.verifier.tick=3
        self.verifier.histories=[dict(times=[s['time'] for s in h],values=[s['value'] for s in h],
                                      errors=[s['epsilon'] for s in h]) for h in fixture.histories]
        self.result=dict(origin=fixture.data['origin'],sequence=3,ready=True,failed=False,physical_refinement_requested=True)

    def event(self,event):self.verifier.physical_event(event,self.result,self.directory)

    def test_complete_begin_bins_end_and_derived_points(self):
        self.event(self.fixture.header)
        for record in self.fixture.records:self.event(record)
        points,mean,summary=self.verifier.physical_verifier.finish()
        end=dict(record='physical_refinement_end',schema='physical_forecast_v1',origin=self.result['origin'],
                 observation_sequence=3,point_bounds=points,strip_mean_pva=mean,summary=summary)
        self.event(end)
        self.assertEqual(self.verifier.physical_end,end)

    def test_unrequested_unready_or_failed_stream_rejected(self):
        for field,value in [('physical_refinement_requested',False),('physical_refinement_requested',1),('ready',False),('failed',True)]:
            with self.subTest(field=field,value=value):
                old=self.result[field];self.result[field]=value
                with self.assertRaises((ValueError,AssertionError)):self.event(self.fixture.header)
                self.result[field]=old

    def test_order_missing_duplicate_and_after_end_reject(self):
        with self.assertRaises(ValueError):self.event(self.fixture.records[0])
        self.event(self.fixture.header)
        with self.assertRaises(ValueError):self.event(self.fixture.header)
        self.event(dict(record='physical_refinement_end',schema='physical_forecast_v1',origin=self.result['origin'],observation_sequence=3))
        with self.assertRaises(ValueError):self.event(self.fixture.records[0])
        with self.assertRaises(ValueError):self.event(dict(self.verifier.physical_end))


if __name__=='__main__':unittest.main()
