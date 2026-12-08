import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('builder', Path(__file__).parents[1] / 'build_position_aim_2026.py')
builder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)


def row(seq, x=10, target=58, status='confirmed', drift=.1):
    return dict(session='test', seq=seq, n=seq, x=x, y=10, cy=10, desiredAim=target,
                status=status, maxFeedPoseDriftInches=drift)


def prepare(rows):
    return builder.prepare(dict(observations=rows, cluster_radius_inches=1,
                                conflict_target_spread_inches=.5, maximum_training_drift_inches=2))


class PositionAimBuilderTest(unittest.TestCase):
    def test_candidates_cannot_shift_confirmed_average(self):
        points, _ = prepare([row(1),row(2,x=10.2,target=58.2),row(3,x=10.1,target=58.4,status='candidate')])
        self.assertEqual(len(points),1)
        self.assertAlmostEqual(points[0]['target'],58.1)
        self.assertAlmostEqual(points[0]['x'],10.1)

    def test_conflicting_nearby_candidate_quarantines_old_confirmation(self):
        points, uses = prepare([row(1),row(2,x=10.2,target=60,status='candidate')])
        self.assertEqual(points,[])
        self.assertEqual(uses['test',1],'conflict / retest')

    def test_candidate_only_reverted_and_moving_never_activate(self):
        points, _ = prepare([row(1,status='candidate'),row(2,status='excluded_reverted'),row(3,drift=3)])
        self.assertEqual(points,[])

    def test_chain_is_not_averaged_across_large_area(self):
        points, _ = prepare([row(1,x=10),row(2,x=10.8),row(3,x=11.6)])
        self.assertEqual(points,[])

    def test_duplicate_source_identity_rejected(self):
        with self.assertRaises(ValueError):prepare([row(1),row(1)])

    def test_deliberate_trial_supersedes_old_local_conflict(self):
        old=row(1,target=58)
        new=row(2,x=10.2,target=60,status='approved_adjustment');new['priority']=1
        points, uses=prepare([old,new])
        self.assertEqual(len(points),1)
        self.assertEqual(points[0]['target'],60)
        self.assertTrue(uses['test',1].startswith('superseded'))
        self.assertEqual(uses['test',2],'active approved adjustment (retest)')

    def test_priority_is_local_and_candidate_cannot_override(self):
        candidate=row(2,x=10.2,target=60,status='candidate');candidate['priority']=1
        points, uses=prepare([row(1),candidate])
        self.assertEqual(points,[])
        self.assertEqual(uses['test',1],'conflict / retest')
        distant=row(2,x=13,target=60);distant['priority']=1
        points, _=prepare([row(1),distant])
        self.assertEqual(len(points),2)

    def test_rejected_new_trial_does_not_override_old_anchor(self):
        rejected=row(2,x=10.2,target=60,status='too_close');rejected['priority']=1
        points, _=prepare([row(1),rejected])
        self.assertEqual(points[0]['target'],58)

    def test_visual_trial_is_explicit_reversible_and_not_a_measurement(self):
        visual=row(2,x=10.2,target=60,status='approved_adjustment',drift=None)
        visual.update(evidenceType='visual_trial',note='User requested picture-only trial',priority=6)
        data=dict(observations=[row(1),visual],cluster_radius_inches=1,
                  conflict_target_spread_inches=.5,maximum_training_drift_inches=2,enable_visual_trials=True)
        points,uses=builder.prepare(data)
        self.assertEqual(points[0]['target'],60)
        self.assertIn('unmeasured',uses['test',2])
        data['enable_visual_trials']=False
        points,uses=builder.prepare(data)
        self.assertEqual(points[0]['target'],58)
        self.assertEqual(uses['test',2],'visual trial disabled')

    def test_visual_trial_cannot_claim_confirmed_without_shooting_evidence(self):
        visual=row(1,drift=None)
        visual.update(evidenceType='visual_trial',note='picture only')
        with self.assertRaises(ValueError):prepare([visual])

    def test_ordinary_missing_drift_remains_excluded(self):
        points,_=prepare([row(1,drift=None)])
        self.assertEqual(points,[])


if __name__ == '__main__':
    unittest.main()
