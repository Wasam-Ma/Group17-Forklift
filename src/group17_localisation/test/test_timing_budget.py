import unittest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from fusion_checks import FusionGate

class TimingBudgetTests(unittest.TestCase):
    def ready(self, **kw):
        gate=FusionGate(warmup=0.0,**kw)
        for source in gate.SOURCES: gate.observe(source,10**9,10.0,10**9)
        gate.ready(10.0,10**9)
        self.assertEqual(gate.state,'READY')
        return gate

    def test_observed_vm_gap_with_fresh_simulated_stamp(self):
        strict=self.ready(); vm=self.ready(wall_timeout=0.75)
        strict.ready(10.358860167,1102000000)
        vm.ready(10.358860167,1102000000)
        self.assertEqual(strict.state,'FAULT');self.assertEqual(vm.state,'READY')

    def test_simulated_staleness_still_faults_with_larger_wall_budget(self):
        gate=self.ready(wall_timeout=0.75)
        gate.ready(10.2,1360000000)
        self.assertEqual(gate.state,'FAULT')
        self.assertEqual(gate.first_fault['ros_timeout_s'],0.35)
        self.assertEqual(gate.first_fault['wall_timeout_s'],0.75)

    def test_paused_simulation_still_has_wall_watchdog_and_fault_latch(self):
        gate=self.ready(wall_timeout=0.75)
        gate.ready(10.76,10**9)
        self.assertEqual(gate.state,'FAULT')
        gate.observe('wheel',1001000000,10.77,1001000000)
        self.assertEqual(gate.state,'FAULT')

    def test_invalid_wall_budget(self):
        for value in (0,-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):FusionGate(wall_timeout=value)
