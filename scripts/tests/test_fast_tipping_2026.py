from pathlib import Path
import sys
import re
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from export_pp_2026 import PEDRO_DIR, SHOT_CONTROLLER, strip_comments, parse_constants, load_opmode, expand, build_pp, robot_settings


class FastTippingExportTest(unittest.TestCase):
    def test_all_routes_shot_counts_and_joins(self):
        source=load_opmode(PEDRO_DIR/'FastTippingWithPartnerTryFor4.java',parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8'))))
        variants=expand(source.commands['autonomousSequence'][1],source)
        self.assertEqual(len(variants),18)
        for v in variants:
            far=v.decisions['startOnFarSide']
            if far:
                if not v.decisions['openingHiveReady']:
                    expected=['farOpeningParkPath'];shots=0
                elif v.decisions['closeHiveReady']:
                    expected=['farFlowerPath','farCloseShotPath','farRandomPickupPath','farRandomShotPath','farParkingPath'];shots=3 if v.decisions['randomHiveReady'] else 2
                else:
                    expected=['farFlowerPath','farCloseShotPath','farTimeoutPath','farParkingPath'];shots=1
            else:
                expected=['gardenPath']
                if v.decisions['getBallCount']:
                    expected+=['gardenBackupPath','gardenReturnPath']
                expected+=['gardenToFarPath','nearFlowerPath','closeReturnPath']
                if v.decisions['closeHiveReady']:
                    expected+=['closeRandomPickupPath','closeRandomShotPath']
                    if v.decisions['rescueSecondTip'] or v.decisions['randomHiveReady']:
                        expected+=['closeParkingPath'];shots=4 if v.decisions['randomHiveReady'] else 3
                    elif v.decisions['shouldRescueThirdTip']:
                        expected+=['randomFarToCloseRescuePath','closeWaitParkingPath'];shots=4
                    else:
                        expected+=['closeParkingPath'];shots=3
                elif v.decisions['rescueSecondTip']:
                    expected+=['closeFallbackPath','closeParkingPath'];shots=3
                else:
                    expected+=['closeWaitParkingPath'];shots=2
            self.assertEqual([e.value for e in v.events if e.kind=='path'],expected)
            self.assertEqual([e.value for e in v.events if e.kind=='shoot'],[.75]*shots)
            pp=build_pp(source,v,robot_settings(),source.constants['FEED_SECONDS'])
            self.assertEqual((pp['startPoint']['x'],pp['startPoint']['y'],pp['startPoint']['headingDeg']),
                             (62.5,132.,90.) if far else (54.178,8.75,270.))
            self.assertEqual(pp['lines'][-1]['endPoint'],{'x':13.,'y':119.})
            for prev,nxt in zip(pp['lines'],pp['lines'][1:]):
                x,y,_=source.poses[source.paths[nxt['name']].points[0]]
                self.assertEqual(prev['endPoint'],{'x':x,'y':y})

    def test_help_cutoffs_use_play_clock(self):
        for name in ('CloseShootingAloneWithTurret', 'CloseWithPartnerWithTurret',
                     'CloseWithPartnerShootingOnlyOnceWithTurret', 'FarWithPartnerWithTurret',
                     'FastTippingWithPartnerTryFor4'):
            text=(PEDRO_DIR/(name+'.java')).read_text(encoding='utf-8')
            guards=re.findall(r'\.(?:farHelpShot|nearHelpShot)\([^;]*?this::(\w+)', text)
            self.assertTrue(guards, name)
            self.assertEqual(set(guards), {'secondsSinceStart'}, name)
            self.assertRegex(text, r'onStartButtonPressed\(\)\s*\{[^}]*startPressedNanos\s*=\s*System.nanoTime\(\)')

    def test_pasted_points_and_heading_schedules(self):
        source=load_opmode(PEDRO_DIR/'FastTippingWithPartnerTryFor4.java',{})
        points={
            'flowerNearFromFar':[(35.,120.),(33.0104,80.6213),(36.8512,49.0427),(13.,50.)],
            'randomPickupBallPath':[(42.924,14.3419),(9.1985,33.5488),(6.7591,117.1081),(20.8415,126.8824)],
            'randomPickupToFarShooting':[(20.8415,126.8824),(27.6998,128.183),(34.6117,125.1512),(35.,120.)],
            'farRoleFlower':[(62.5,132.),(53.1205,113.1974),(46.22,128.8)],
            'farRoleThroughHiveToShoot':[(46.22,128.8),(68.3998,120.9034),(55.0683,48.7004),(61.1702,14.5853)],
            'farRoleRandomPickupFromClose':[(61.1702,14.5853),(55.5065,57.6591),(69.2362,126.9376),(57.9662,126.4726)],
            'farRoleShootingFromRandomPickup':[(57.9662,126.4726),(57.1986,127.0774),(56.9808,125.4761)],
            'farRoleParking':[(56.9808,125.4761),(27.0305,115.6652),(13.,119.)],
        }
        for name,expected in points.items():
            self.assertEqual([source.poses[p][:2] for p in source.paths[name].points],expected,name)
        for name,expected in [('farRoleThroughHiveToShoot',[.7157,.7949,1]),('farRoleRandomPickupFromClose',[.096,.9454,1])]:
            self.assertEqual([t for t,_ in source.paths[name].heading['segments']],expected)
        self.assertEqual(source.paths['randomPickupBallPath'].heading['type'],'tangential')


if __name__=='__main__':
    unittest.main()
