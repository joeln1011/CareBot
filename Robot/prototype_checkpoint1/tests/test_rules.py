"""Dose-safety rule tests. Run from the project folder:  python -m unittest -v"""
import os
import sys
import tempfile
import unittest
from datetime import datetime, timedelta

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from store import DoseError, Store  # noqa: E402

MON_6PM = datetime(2026, 10, 19, 18, 0)       # a Monday


class Rules(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.s = Store(os.path.join(self.tmp, "d.json"))
        self.s.update_settings({"times": {"AM": "08:00", "PM": "18:00"}})
        self.s.add_med({"name": "Donepezil", "pills": 1, "times": ["AM", "PM"], "supply": 60})
        self.s.load_slots(now=MON_6PM)

    def test_due_dose_is_deliverable(self):
        d = self.s.check_deliverable("2026-10-19TPM", now=MON_6PM)
        self.assertEqual(d["slot"], 2)

    def test_too_early(self):
        with self.assertRaisesRegex(DoseError, "Too early"):
            self.s.check_deliverable("2026-10-19TPM", now=MON_6PM - timedelta(hours=2))

    def test_never_twice(self):
        self.s.record("2026-10-19TPM", "given", "test")
        with self.assertRaisesRegex(DoseError, "already recorded"):
            self.s.check_deliverable("2026-10-19TPM", now=MON_6PM)
        with self.assertRaises(DoseError):
            self.s.record("2026-10-19TPM", "given", "test")

    def test_missed_needs_approval(self):
        late = MON_6PM + timedelta(minutes=90)
        with self.assertRaisesRegex(DoseError, "approve"):
            self.s.check_deliverable("2026-10-19TPM", now=late)
        self.s.approve_late("2026-10-19TPM", now=late)
        self.s.check_deliverable("2026-10-19TPM", now=late)

    def test_slot_must_be_filled(self):
        self.s.empty_slot(2)
        with self.assertRaisesRegex(DoseError, "isn't filled"):
            self.s.check_deliverable("2026-10-19TPM", now=MON_6PM)

    def test_slot_is_for_one_date(self):
        # Monday's morning slot was filled for next Monday, since today's morning had closed.
        slot1 = next(x for x in self.s.carousel(MON_6PM) if x["slot"] == 1)
        self.assertEqual(slot1["for_date"], "2026-10-26")

    def test_cup_must_be_empty(self):
        self.s.set_cup(True, "earlier")
        with self.assertRaisesRegex(DoseError, "cup still holds"):
            self.s.check_deliverable("2026-10-19TPM", now=MON_6PM)

    def test_minimum_gap(self):
        self.s.update_settings({"times": {"AM": "11:30", "PM": "13:00"}, "min_gap_hours": 4})
        self.s.data["log"].append({"key": "2026-10-19TAM", "status": "given",
                                   "at": "2026-10-19T11:40:00", "checks": {}})
        with self.assertRaisesRegex(DoseError, "hours apart"):
            self.s.check_deliverable("2026-10-19TPM", now=datetime(2026, 10, 19, 13, 0))

    def test_fill_uses_bottle_supply(self):
        # 14 slots × 1 pill came out of the 60-pill bottle.
        self.assertEqual(self.s.data["meds"][0]["supply"], 46)


if __name__ == "__main__":
    unittest.main()
