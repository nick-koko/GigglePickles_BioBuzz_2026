import importlib.util
import json
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('rpm_trial',ROOT/'scripts/build_shot_rpm_trial_2026.py')
rpm=importlib.util.module_from_spec(spec)
spec.loader.exec_module(rpm)

class RpmTrialTest(unittest.TestCase):
    def test_sensible_linear_curve_is_unchanged(self):
        self.assertEqual(rpm.smooth_rpm([(40,2900),(50,3050),(60,3200)]),[2900,3050,3200])

    def test_conflicting_points_become_monotone_and_slope_limited(self):
        points=[(40,3000),(40.1,3200),(50,2900),(60,3400)]
        fitted=rpm.smooth_rpm(points)
        for i in range(len(points)-1):
            slope=(fitted[i+1]-fitted[i])/(points[i+1][0]-points[i][0])
            self.assertGreaterEqual(slope,-1e-6)
            self.assertLessEqual(slope,30+1e-6)
        self.assertTrue(all(2900<=v<=3400 for v in fitted))

    def test_bad_distances_and_settings_are_rejected(self):
        for points in [[(40,3000),(40,3100)],[(50,3000),(40,3100)],[(40,float('nan')),(50,3000)]]:
            with self.assertRaises(ValueError):rpm.smooth_rpm(points)
        with self.assertRaises(ValueError):rpm.smooth_rpm([(40,3000),(50,3100)],-1)

    def test_active_java_rows_match_the_reversible_trial(self):
        if not json.loads((ROOT/'scripts/shot_rpm_visual_trial_2026.json').read_text()).get('enabled'):
            self.skipTest('Experimental smoothing superseded by approved measured tuning points')
        baseline=json.loads(rpm.BACKUP.read_text())['rows']
        expected=rpm.smooth_rpm([(p['distance'],p['rpm']) for p in baseline])
        matches=list(rpm.PATTERN.finditer(rpm.SOURCE.read_text()))
        self.assertEqual(len(matches),len(baseline))
        for m,p,value in zip(matches,baseline,expected):
            self.assertEqual(float(m[2]),p['distance'])
            self.assertEqual(float(m[3]),value)
            self.assertIn('0.4, 0.4, 0.30',m[4])

if __name__=='__main__':unittest.main()
