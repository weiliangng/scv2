"""Physical-duration contracts for the 25 kHz resource-only port."""
import re
import unittest
from pathlib import Path
from scv2_sim.model import FW

class ResourceTimingTests(unittest.TestCase):
    def test_sampling_change_preserves_physical_windows(self):
        hz=FW['SCAP_ADC_ISR_HZ']
        self.assertEqual(hz,25000)
        self.assertAlmostEqual(FW['SCAP_ADC_ISR_INTERVAL_S']*hz,1)
        self.assertAlmostEqual(FW['SCAP_CHASSIS_POWER_AVG_SAMPLES']/hz,.002)
        self.assertAlmostEqual(FW['SCAP_ENERGY_ISR_BLOCK_SAMPLES']/hz,.001)
        self.assertAlmostEqual(FW['SCAP_DIR_MIN_TRANSITION_ISR_CYCLES']/hz,
                               FW['SCAP_DIR_MIN_TRANSITION_INTERVAL_US']/1e6)
        root=Path(__file__).resolve().parents[1]
        text=(root/'Core/Src/main.c').read_text(encoding='utf-8')
        reload=int(re.search(r'htim2.Init.Period = (\d+);',text)[1])
        self.assertEqual(96000000/(reload+1),hz)
        self.assertIn('TIM2.PeriodNoDither='+str(reload),(root/'test.ioc').read_text())
