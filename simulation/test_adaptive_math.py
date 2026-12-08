"""Single-precision MCU kernels against independent NumPy solutions."""
import ctypes as ct
from pathlib import Path
import unittest
import numpy as np

DLL = Path(__file__).resolve().parents[1]/'build/policy-test/scap_power_policy.dll'
Vector = ct.c_float * 4
Matrix = Vector * 4


class Information(ct.Structure):
    _fields_ = [('matrix', Matrix), ('rhs', Vector)]


@unittest.skipUnless(DLL.exists(), 'Build native math/policy test DLL first')
class AdaptiveMathTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lib = ct.CDLL(str(DLL))
        cls.lib.ScapAdaptiveMath_Solve.argtypes = [ct.POINTER(Vector), ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
        cls.lib.ScapAdaptiveMath_Solve.restype = ct.c_bool
        cls.lib.ScapAdaptiveMath_Accumulate.argtypes = [ct.POINTER(Information), ct.POINTER(ct.c_float), ct.c_float, ct.c_float]
        cls.lib.ScapAdaptiveMath_Accumulate.restype = ct.c_bool
        cls.lib.ScapAdaptiveMath_Inverse.argtypes = [ct.c_float]*4+[ct.POINTER(ct.c_float)]*2
        cls.lib.ScapAdaptiveMath_Inverse.restype = ct.c_bool

    def test_float32_solutions_match_numpy(self):
        rng = np.random.default_rng(17)
        for _ in range(1000):
            phi = rng.normal(size=(12,4))*[5,1,5,1]
            matrix = np.asarray(phi.T@phi+np.diag([100,1,100,1]),dtype=np.float32)
            rhs = np.asarray(rng.normal(size=4),dtype=np.float32)
            actual = Vector()
            self.assertTrue(self.lib.ScapAdaptiveMath_Solve(Matrix(*[Vector(*r) for r in matrix]),Vector(*rhs),actual))
            np.testing.assert_allclose(actual,np.linalg.solve(matrix,rhs),rtol=2e-4,atol=1e-6)

    def test_rejected_inputs_leave_state_and_solution_untouched(self):
        state=Information(); before=bytes(state)
        self.assertFalse(self.lib.ScapAdaptiveMath_Accumulate(ct.byref(state),Vector(1,2,3,float('nan')),1,1))
        self.assertEqual(bytes(state),before)
        output=Vector(1,2,3,4)
        self.assertFalse(self.lib.ScapAdaptiveMath_Solve(Matrix(),Vector(),output))
        self.assertEqual(list(output),[1,2,3,4])
        bad=Matrix(*[Vector(*r) for r in np.diag([1,1,1,-1])])
        self.assertFalse(self.lib.ScapAdaptiveMath_Solve(bad,Vector(),output))
        self.assertEqual(list(output),[1,2,3,4])

    def test_information_and_inverse_match_equations(self):
        state=Information(); phi=np.array([20,8,-30,6.],dtype=np.float32);y=3.;weight=.25
        self.assertTrue(self.lib.ScapAdaptiveMath_Accumulate(ct.byref(state),Vector(*phi),y,weight))
        np.testing.assert_array_equal(state.matrix,weight*np.outer(phi,phi))
        np.testing.assert_array_equal(state.rhs,weight*phi*y)
        a,b=ct.c_float(),ct.c_float()
        self.assertTrue(self.lib.ScapAdaptiveMath_Inverse(2754.777,-124.091,1.06,.45,ct.byref(a),ct.byref(b)))
        self.assertAlmostEqual(b.value,-124.091/1.06,places=4)
        self.assertAlmostEqual(a.value,2754.777+124.091*.45/1.06,places=3)


if __name__=='__main__':unittest.main()
