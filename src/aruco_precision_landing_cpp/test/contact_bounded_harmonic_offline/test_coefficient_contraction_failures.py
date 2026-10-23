import copy,unittest
from unittest.mock import patch
import numpy as np
import coefficient_contraction as tested
from lifted_enclosure import EnclosureFailure,solve
from state_rotation_enclosure import predict as parent_predict


class ContractionFailureTest(unittest.TestCase):
    def test_subthreshold_empty_set_keeps_parent_cover(self):
        a=np.array([[0.,0,1.,0,0,0],[0.,0,-1.,0,0,0]])
        record=tested.coefficient_caps(a,np.array([-1e-12,-1e-12]),[1.]*6)
        self.assertEqual(record['kind'],'PARENT_COVER_FALLBACK')
        self.assertIn('uncertified',record['reason'])
    def test_later_lp_failure_retains_processed_leaf_and_channels(self):
        times=np.linspace(0.,1.,8).tolist();values=[.03*np.sin(.7*t)for t in times]
        job=dict(times=times,values=[values]*5,noise=[.01]*5,origin=1.)
        bases=[solve(times,values,.01,i,1.,max_depth=1)for i in range(5)];parent=parent_predict(job,bases)
        snapshot=copy.deepcopy(bases);original=tested.lp;calls=0
        def failing(c,a,b,box,stage,events):
            nonlocal calls
            calls+=1
            if calls==6:raise EnclosureFailure(dict(stage=stage,message='injected operational failure',c=c.tolist(),A_ub=a.tolist(),b_ub=b.tolist(),bounds=box))
            return original(c,a,b,box,stage,events)
        with patch.object(tested,'lp',side_effect=failing):
            with self.assertRaises(EnclosureFailure)as raised:tested.predict(job,bases,parent['channels'],parent['epsilons'])
        details=raised.exception.details
        self.assertEqual(details['channel'],2);self.assertEqual(len(details['completed_channels']),2)
        self.assertEqual(len(details['completed_refinements']),1);self.assertTrue(details['A_ub']);self.assertEqual(bases,snapshot)


if __name__=='__main__':unittest.main()
