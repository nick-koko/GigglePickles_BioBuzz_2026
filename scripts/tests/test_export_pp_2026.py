from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from export_pp_2026 import PEDRO_DIR,SHOT_CONTROLLER,strip_comments,parse_constants,load_opmode,expand,build_pp,robot_settings


class PedroExportTest(unittest.TestCase):
    def test_far_partner_turret_routes(self):
        constants=parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8')))
        source=load_opmode(PEDRO_DIR/'FarWithPartnerWithTurret.java',constants)
        variants=expand(source.commands['autonomousSequence'][1],source)
        self.assertEqual(len(variants),5)
        for variant in variants:
            events=[(e.kind,e.value) for e in variant.events]
            paths=[e.value for e in variant.events if e.kind=='path']
            self.assertEqual(paths[:2],['farShootingFromStartPath','flowerfarPath'])
            self.assertNotIn('farshooting2Path',paths)
            flower_index=events.index(('path','flowerfarPath'))
            after_pickup=events[flower_index+1:]
            shot_index=next(i for i,e in enumerate(after_pickup) if e[0]=='shoot')
            self.assertFalse(any(e[0]=='path' for e in after_pickup[:shot_index]))
            extended='PartnerPreloadsOnly' in variant.labels
            shots=[e for e in variant.events if e.kind=='shoot']
            expected_shots=4 if 'FinalCloseShot' in variant.labels else 3 if extended else 2
            self.assertEqual(len(shots),expected_shots)
            if extended:
                self.assertIn('gardenThroughHivePath',paths)
                self.assertIn('closeshoot2Path',paths)
                self.assertIn('flowerNearFromClosePath',paths)
                self.assertEqual('gardenBackupPath' in paths,'GardenRetry' in variant.labels)
            else:
                self.assertEqual(paths,['farShootingFromStartPath','flowerfarPath','farParkingPath'])
            pp=build_pp(source,variant,robot_settings(),source.constants['FEED_SECONDS'])
            self.assertEqual(pp['startPoint']['y'],134)
            self.assertEqual(pp['startPoint']['headingDeg'],90)
            self.assertEqual(pp['lines'][1]['endPoint'],{'x':46.72,'y':128.8})
            names=[line['name'] for line in pp['lines']]
            self.assertNotIn('farshooting2',names)
            self.assertEqual(names[2],'flowerRetreat')
            if extended:
                self.assertEqual(names[3:5],['throughHive','gardenFromHive'])
            self.assertEqual(pp['lines'][-1]['endPoint'],{'x':13.,'y':119.})

    def test_partner_turret_routes(self):
        constants=parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8')))
        old=load_opmode(PEDRO_DIR/'CloseWithPartner.java',constants)
        new=load_opmode(PEDRO_DIR/'CloseWithPartnerWithTurret.java',constants)
        before=expand(old.commands['autonomousSequence'][1],old)
        after=expand(new.commands['autonomousSequence'][1],new)
        self.assertEqual(len(after),6)
        self.assertEqual(len(after),len(before))
        for original,converted in zip(before,after):
            self.assertEqual(original.decisions,converted.decisions)
            if 'HelpFar' in converted.labels:
                expected=[('shoot',.8),('path','gardenintakeFromClosePath'),
                          ('wait',new.constants['GARDEN_INTAKE_WAIT_SECONDS'])]
                if 'GardenRetry' in converted.labels:
                    expected += [('path','gardenBackupPath'),('path','gardenReturnPath'),
                                 ('wait',new.constants['GARDEN_RETRY_WAIT_SECONDS'])]
                expected += [('path','gardenToFarPath'),('shoot',.8),('path','flowerNearFromFarPath'),
                             ('wait',new.constants['FLOWERY_WAIT_SECONDS']),
                             ('path','closeShoot3FromFlowerNearPath'),('wait',4.75),
                             ('shoot',.8),('path','parkingPath')]
            else:
                expected=[(e.kind,e.value) for e in original.events if not(e.kind=='path' and e.value=='closeshootPath')]
            self.assertEqual(expected,[(e.kind,e.value) for e in converted.events])
            self.assertEqual(converted.events[0].kind,'shoot')
            self.assertEqual(next(e.value for e in converted.events if e.kind=='path'),'gardenintakeFromClosePath')
            pp=build_pp(new,converted,robot_settings(),new.constants['FEED_SECONDS'])
            self.assertEqual(pp['startPoint']['headingDeg'],270)
            self.assertNotIn('closeShoot1',[p['name'] for p in pp['lines']])
            exit_path=next(p for p in pp['lines'] if p['name']==('gardenToFarShooting' if 'HelpFar' in converted.labels else 'closeShoot2'))
            x,y,_=new.poses['closeShoot2Control1']
            self.assertEqual(exit_path['controlPoints'][0],{'x':x,'y':y})

    def test_full_collection_wrapper_preserves_garden_and_retry_paths(self):
        source=load_opmode(PEDRO_DIR/'CloseShootingAloneWithTurret.java',
                           parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8'))))
        variants=expand(source.commands['collectFromGarden'][1],source)
        self.assertEqual(len(variants),2)
        paths=[[e.value for e in v.events if e.kind=='path'] for v in variants]
        self.assertIn(['gardenPath'],paths)
        self.assertIn(['gardenPath','gardenBackupPath','gardenReturnPath'],paths)

    def test_turret_helper_commands_export_both_flowers_and_all_four_shots(self):
        source=load_opmode(PEDRO_DIR/'CloseShootingAloneWithTurret.java',
                           parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8'))))
        variants=expand(source.commands['autonomousSequence'][1],source)
        self.assertEqual(len(variants),4)
        for v in variants:
            shots=[e for e in v.events if e.kind=='shoot']
            self.assertEqual(len(shots),4)
            self.assertEqual([s.value for s in shots],[.8]*4)
            self.assertEqual(v.events[0].kind,'shoot')
            pp=build_pp(source,v,robot_settings(),source.constants['FEED_SECONDS'])
            retry='GardenRetry' in v.labels
            far='LastShotFar' in v.labels
            self.assertEqual(len(pp['lines']),9 if retry else 7)
            self.assertEqual(pp['startPoint']['headingDeg'],270)
            self.assertEqual(pp['lines'][0]['waitBeforeMs'],800)
            names=[line['name'] for line in pp['lines']]
            self.assertIn('flowerFar',names)
            self.assertIn('flowerNearFromFar',names)
            self.assertEqual(names[-2:],['farShootingFromNearFlower','parkingFromFar'] if far
                             else ['closeShootingFromFlower','parking'])
            # Both return and parking must use the same late-bound decision.
            self.assertEqual(v.decisions['shootLastBallsFromFar'],far)
            end=source.poses['parking']
            self.assertEqual(pp['lines'][-1]['endPoint'],{'x':end[0],'y':end[1]})
            self.assertEqual(len(pp['lines'][0]['controlPoints']),2)
            garden=source.poses['gardenintakeFromClose']
            self.assertEqual(pp['lines'][0]['endPoint'],{'x':garden[0],'y':garden[1]})
            controls=[source.poses[name] for name in ['gardenintakeFromCloseControl1','gardenintakeFromCloseControl2']]
            self.assertEqual(pp['lines'][0]['controlPoints'],[{'x':x,'y':y} for x,y,_ in controls])
            departure=next(line for line in pp['lines'] if line['name']=='gardenToFarShooting')
            self.assertEqual([s['endProgress'] for s in departure['heading']['piecewiseHeading']['segments']],[.6752,.8376,1])



if __name__=='__main__':unittest.main()
