import importlib.util
import json
import math
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('trial',ROOT/'scripts/build_goal_visual_trial_2026.py')
trial=importlib.util.module_from_spec(spec)
spec.loader.exec_module(trial)


class GoalVisualTrialTest(unittest.TestCase):
    def test_both_halves_of_every_anchor_fit_the_explicit_picture_guide(self):
        data=json.loads(trial.LEDGER.read_text());rules=json.loads(trial.RULES.read_text())
        # A hypothetical newly approved full-picture trial must outrank later measured imports.
        priority=max(r.get('priority',0) for r in data['observations'])+1
        generated,_,_=trial.build_trial(data,dict(rules,target_x_blend=1.0,priority=priority))
        points,_=trial.builder.prepare(generated)
        for p in points:
            for y,ref,plane in [(p['y'],60,rules['lower_slice_y']),
                                (144-p['y'],84,rules['upper_slice_y'])]:
                cross=p['x']+(p['target']-p['x'])*(plane-y)/(ref-y)
                self.assertGreaterEqual(cross+1e-8,rules['interior_x_min'])
                self.assertLessEqual(cross-1e-8,rules['interior_x_max'])

    def test_generation_is_idempotent_and_rollback_restores_originals(self):
        data=json.loads(trial.LEDGER.read_text());rules=json.loads(trial.RULES.read_text())
        generated,baseline,changes=trial.build_trial(data,rules)
        again,_,_=trial.build_trial(generated,rules)
        self.assertEqual(generated,again)
        restored,_=trial.builder.prepare(dict(generated,enable_visual_trials=False))
        self.assertEqual([(p['x'],p['y'],p['target']) for p in restored],
                         [(p['x'],p['y'],p['target']) for p in baseline])
        self.assertTrue(changes)
        for row in generated['observations']:
            if row.get('evidenceType')=='visual_trial':
                self.assertIsNone(row['maxFeedPoseDriftInches'])
                self.assertNotIn('rpm',row)

    def test_halfway_values_preserve_originals_without_accumulating(self):
        data=json.loads(trial.LEDGER.read_text());rules=json.loads(trial.RULES.read_text())
        generated,_,changes=trial.build_trial(data,dict(rules,target_x_blend=.5))
        self.assertTrue(changes)
        for point in changes:
            self.assertAlmostEqual(point['after'],(point['before']+point['pictureTarget'])/2)
        repeated,_,_=trial.build_trial(generated,dict(rules,target_x_blend=.5))
        self.assertEqual(generated,repeated)
        for invalid in (-1,2,float('nan')):
            with self.assertRaises(ValueError):trial.build_trial(data,dict(rules,target_x_blend=invalid))

    def test_invalid_slice_is_rejected(self):
        rules=json.loads(trial.RULES.read_text())
        with self.assertRaises(ValueError):trial.constraints(100,60,rules)


if __name__=='__main__':unittest.main()
