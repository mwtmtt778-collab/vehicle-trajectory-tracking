"""Cross-check preview gain indexing against an augmented DARE."""
import unittest
import numpy as np
from scipy.linalg import solve_discrete_are
from tracking_control.preview_controller import Preview, FR, FR_Q, MKZ, MKZ_Q
from tracking_tools.paper2020 import step_response

class PreviewTests(unittest.TestCase):
    def test_augmented(self):
        for car,v,q in [(FR,4,FR_Q),(FR,5,FR_Q),(MKZ,15,MKZ_Q)]:
            model = Preview(car,v,q)
            n=12
            A=np.zeros((4+n,4+n))
            A[:4,:4]=model.A
            A[:4,4]=model.D
            A[4:,4:]=np.eye(n,k=1)
            B=np.r_[model.B,np.zeros(n)]
            P=solve_discrete_are(A,B[:,None],np.diag(np.r_[q,np.zeros(n)]),[[1.]])
            expected=B@P@A/(1+B@P@B)
            np.testing.assert_allclose(np.r_[model.kc,model.kd[:n]],expected,atol=1e-9)
            self.assertLess(max(abs(np.linalg.eigvals(model.closed))),1.)
            self.assertEqual(len(model.kd),201 if car==FR else 51)

    def test_step(self):
        base=step_response(None)
        pre=step_response(2)
        self.assertTrue(np.all(base[:60,6]==0))
        self.assertGreater(np.max(abs(pre[:60,6])),.001)
        self.assertAlmostEqual(base[-1,2],-.18,delta=.01)
        self.assertLess(abs(pre[-1,2]),.005)

if __name__=='__main__':
    unittest.main()
