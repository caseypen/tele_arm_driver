"""Check live feedback and edit gating without any motor publisher or ROS graph."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mit_trial_data import Sample
from tele_arm_mit_tuning_gui import LiveMonitor, Studio


class LiveTest(unittest.TestCase):
    def test_freshness_uses_physical_stamp_and_elapsed_receipt_time(self):
        monitor = LiveMonitor('tail_arm_j1', (), None)
        fb = Sample('fb', 1_000_000_000, 1_003_000_000, 'header', 2., 0., .2, 4,
                    enabled=1, connected=1)
        monitor.latest['fb'] = (100_000_000, fb)
        with patch('time.monotonic_ns', return_value=140_000_000):
            self.assertTrue(monitor.healthy())
            for changed in (fb._replace(clock='receipt'), fb._replace(enabled=0),
                            fb._replace(fault=1), fb._replace(receipt_ns=2_000_000_000)):
                monitor.latest['fb'] = (100_000_000, changed)
                self.assertFalse(monitor.healthy())
        monitor.latest['fb'] = (100_000_000, fb)
        with patch('time.monotonic_ns', return_value=160_000_000):
            self.assertFalse(monitor.healthy())

    def test_manual_edits_only_send_in_active_online_session(self):
        ui = Mock()
        ui.online = ui.active = ui.dirty = True
        ui.pending = False
        ui.can_tune.return_value = True
        Studio.flush_edits(ui)
        ui.command.assert_called_once_with('update')
        ui.command.reset_mock()
        for key in ('online', 'active', 'dirty'):
            setattr(ui, key, False)
            Studio.flush_edits(ui)
            setattr(ui, key, True)
        ui.pending = 'update'
        Studio.flush_edits(ui)
        ui.pending = False
        ui.can_tune.return_value = False
        Studio.flush_edits(ui)
        ui.suspend_edits.assert_called_once()
        ui.command.assert_not_called()


if __name__ == '__main__':
    unittest.main()
