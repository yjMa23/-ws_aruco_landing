#!/usr/bin/env python3
from fractions import Fraction
import unittest
import numpy as np
from qualify_joint_uncertainty import conformal_quantile, freeze_artifact, evaluate_episode, SCENES


class JointUncertaintyTest(unittest.TestCase):
    def test_finite_rank_and_insufficient_count(self):
        self.assertEqual(conformal_quantile(range(99)), (98., 99))
        self.assertEqual(conformal_quantile(range(19), Fraction(1,20)), (18.,19))
        with self.assertRaises(AssertionError): conformal_quantile(range(98))
        with self.assertRaises(AssertionError): conformal_quantile([float('nan')]*99)

    def test_all_channels_and_horizons_have_one_episode_score(self):
        freeze={'scales':{s:np.ones((21,4)).tolist() for s in SCENES},'selection':{'config_id':3},'supported_rule':'test','estimator_parameters_overrides':{}}
        scores={s:[float(k+1) for k in range(99)] for s in SCENES}
        scores['combined'][-1]=200.
        artifact=freeze_artifact(freeze,scores,'c'*64,'d'*64)
        self.assertEqual(artifact['q']['combined'],200.)
        self.assertTrue(all(r['position_m']==200. and r['angular_velocity_radps']==200. for r in artifact['global_bounds']))
        self.assertFalse(artifact['runtime_qualified'])
        self.assertFalse(artifact['continuous_time_qualified'])

    def test_observable_warmup_and_reinitialization_gate(self):
        rows=[]
        for tick in range(30):
            for j in range(21):
                row=np.zeros(28);row[0]=1;row[1]=tick;row[2]=1000+tick*.05
                row[3]=1;row[4]=0 if tick==0 else 2 if tick==22 else 1
                row[7]=j*.05;row[19]=1;rows.append(row)
        value=evaluate_episode({'scene':'static','seed':'1'},np.array(rows),30)
        self.assertEqual(np.flatnonzero(value['supported']).tolist(),[19,20,21])
        self.assertEqual(value['counts'][22],1)


if __name__=='__main__': unittest.main()
