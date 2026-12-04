from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from export_pp_2026 import PEDRO_DIR,SHOT_CONTROLLER,strip_comments,parse_constants,load_opmode,expand,build_pp,robot_settings


class PedroExportTest(unittest.TestCase):
    def test_turret_helper_commands_export_both_flowers_and_all_four_shots(self):
        source=load_opmode(PEDRO_DIR/'CloseShootingAloneWithTurret.java',
                           parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8'))))
        variants=expand(source.commands['autonomousSequence'][1],source)
        self.assertEqual(len(variants),2)
        for v in variants:
            shots=[e for e in v.events if e.kind=='shoot']
            self.assertEqual(len(shots),4)
            self.assertEqual([s.value for s in shots],[.8]*4)
            self.assertEqual(v.events[0].kind,'shoot')
            pp=build_pp(source,v,robot_settings(),source.constants['FEED_SECONDS'])
            retry='GardenRetry' in v.labels
            self.assertEqual(len(pp['lines']),9 if retry else 7)
            self.assertEqual(pp['startPoint']['headingDeg'],270)
            self.assertEqual(pp['lines'][0]['waitBeforeMs'],800)
            names=[line['name'] for line in pp['lines']]
            self.assertIn('flowerFar',names);self.assertIn('flowerNearFromFar',names)
            self.assertEqual(names[-1],'parking')
            self.assertEqual(len(pp['lines'][0]['controlPoints']),2)
            segments=pp['lines'][0]['heading']['piecewiseHeading']['segments']
            self.assertEqual([s['endProgress'] for s in segments],[.5783,.8468,1])
            self.assertEqual(segments[0]['parameters'],{'startDeg':270,'endDeg':250})
            self.assertEqual(segments[-1]['parameters'],{'startDeg':250,'endDeg':270})
            self.assertEqual(pp['lines'][0]['endPoint'],{'x':9.5532,'y':7.3203})
            self.assertEqual(pp['lines'][0]['controlPoints'],[{'x':31.5941,'y':24.4275},{'x':11.6133,'y':18.9712}])
            departure=next(line for line in pp['lines'] if line['name']=='gardenToFarShooting')
            self.assertEqual([s['endProgress'] for s in departure['heading']['piecewiseHeading']['segments']],[.6752,.8376,1])


if __name__=='__main__':unittest.main()
