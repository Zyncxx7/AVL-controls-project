"""Checks for the steady-spin equations and solver wiring."""
from pathlib import Path
import math
import sys
import unittest
import numpy as np
from scipy.optimize import least_squares
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'04_nonlinear_6dof'))
import solve as model
import spin_trim as spin

class SpinChecks(unittest.TestCase):
    def test_body_rates_produce_constant_bank_pitch_and_requested_heading_rate(self):
        for bank in (-.7,0.,.9):
            for pitch in (-.9,0.,.6):
                for omega in (-1.,.5):
                    # Independently check the kinematics returned by the shared EOM.
                    rates = spin.spin_rates([.3,.12,pitch,0.,0.,0.],30.,omega,.2,1000.,bank)
                    self.assertAlmostEqual(rates[6],0.)
                    self.assertAlmostEqual(rates[7],0.)
                    self.assertAlmostEqual(rates[8],omega)

    def test_residuals_recover_known_zero_rotation_equilibrium(self):
        alphas,elevators,throttles = model.find_trim(70,stalled=1)
        self.assertTrue(alphas)
        a,e,t = alphas[0],elevators[0],throttles[0]
        expected = np.array([a,0.,a,e*model.DEG,0.,0.])
        args = (70*model.KNOT,0.,t,0.,0.)
        np.testing.assert_allclose(spin.residuals(expected,*args),0.,atol=1e-8)
        fit = least_squares(spin.residuals,expected+[.003,.01,.004,.003,.003,-.003],
                            args=args,xtol=1e-12,ftol=1e-12,gtol=1e-12)
        np.testing.assert_allclose(spin.residuals(fit.x,*args),0.,atol=1e-8)
        np.testing.assert_allclose(fit.x,expected,atol=1e-7)

    def test_unphysical_inputs_are_rejected(self):
        with self.assertRaises(ValueError): spin.find_spin(60,0,0,1000,0)
        with self.assertRaises(ValueError): spin.find_spin(60,60,2,1000,0)
        with self.assertRaises(ValueError): spin.find_spin(60,60,0,-1,0)

    def test_non_equilibrium_optimizer_result_is_rejected(self):
        answer,rates,accepted = spin.find_spin(60,60,0,1000,0)
        self.assertFalse(accepted)
        self.assertGreater(max(abs(v) for v in rates[:3]),spin.ACCEL_TOL)
        self.assertTrue(all(math.isfinite(v) for v in rates))

if __name__ == '__main__':
    unittest.main()
