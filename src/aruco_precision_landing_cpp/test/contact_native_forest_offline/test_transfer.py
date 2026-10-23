import copy,unittest
from compose_continuous import verify_nominal
class Transfer(unittest.TestCase):
    def setUp(self):
        self.spec={'reference':0.,'offset':0.,'frequency':0.,'harmonic':False,'scale':[2.,4.]};curve={k:self.spec[k]for k in ['reference','offset','frequency','harmonic']};curve['coefficients']=[.5,1.,0.,0.];self.axis={'curve':curve,'nominal':{'valid':True,'status':0,'curve':copy.deepcopy(curve),'primal':[.25,.25,0.]},'lower':[[.5]],'upper':[[.6]]}
    def test_original_nominal_identity(self):self.assertLess(verify_nominal(self.axis,self.spec,0.),2e-10)
    def test_bad_slope_or_frequency_rejected(self):
        for key in ['frequency','coefficients']:
            x=copy.deepcopy(self.axis)
            if key=='frequency':x['curve'][key]=.1
            else:x['curve'][key][1]=1.1
            x['nominal']['curve']=copy.deepcopy(x['curve'])
            with self.assertRaises(AssertionError):verify_nominal(x,self.spec,0.)
if __name__=='__main__':unittest.main()
