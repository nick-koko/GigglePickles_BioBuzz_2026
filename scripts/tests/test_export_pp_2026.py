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
        self.assertEqual(len(variants),6)
        for variant in variants:
            events=[(e.kind,e.value) for e in variant.events]
            paths=[e.value for e in variant.events if e.kind=='path']
            self.assertEqual(variant.events[0].kind,'shoot')
            self.assertEqual(paths[0],'flowerfarPath')
            self.assertNotIn('farShootingFromStartPath',paths)
            after_pickup=events[events.index(('path','flowerfarPath'))+1:]
            shot_index=next(i for i,e in enumerate(after_pickup) if e[0]=='shoot')
            self.assertFalse(any(e[0]=='path' for e in after_pickup[:shot_index]))
            extended='PartnerPreloadsOnly' in variant.labels
            shots=sum(e.kind=='shoot' for e in variant.events)
            if extended:
                self.assertIn('closeFlowerTransitPath',paths)
                self.assertIn('closeFlowerApproachPath',paths)
                self.assertIn('closeShotFromFlowerPath',paths)
                if variant.decisions['closeHiveReady']:
                    self.assertIn('gardenFromClosePath',paths)
                    self.assertLess(paths.index('closeFlowerApproachPath'),paths.index('gardenFromClosePath'))
                    self.assertEqual(shots,4 if 'FinalCloseShot' in variant.labels else 3)
                    self.assertEqual('gardenBackupPath' in paths,'GardenRetry' in variant.labels)
                    self.assertEqual(paths[-1],'farParkingFromClosePath' if 'FinalCloseShot' in variant.labels else 'farParkingAfterGardenPath')
                else:
                    self.assertNotIn('gardenFromClosePath',paths)
                    self.assertEqual(paths[-2:],['closeToFarPath','farParkingAfterFallbackPath'])
                    self.assertEqual(shots,3)
            else:
                self.assertEqual(paths,['flowerfarPath','farParkingPath'])
                self.assertEqual(shots,2)
            pp=build_pp(source,variant,robot_settings(),source.constants['FEED_SECONDS'])
            self.assertEqual(pp['startPoint']['x'],62.5)
            self.assertEqual(pp['startPoint']['y'],132)
            self.assertEqual(pp['startPoint']['headingDeg'],90)
            self.assertEqual(pp['lines'][0]['endPoint'],{'x':46.22,'y':128.8})
            names=[line['name'] for line in pp['lines']]
            self.assertNotIn('farShootingFromStart',names)
            self.assertFalse(any('retreat' in name.lower() for name in names))
            self.assertEqual(pp['lines'][0]['controlPoints'],[{'x':53.1205,'y':113.1974}])
            previous=source.poses['start'][:2]
            for line in pp['lines']:
                path=source.paths[line['name']]
                self.assertEqual(previous,source.poses[path.points[0]][:2])
                previous=source.poses[path.points[-1]][:2]
            if extended:
                self.assertLess(names.index('closeFlowerFromHive'),names.index('closeShootingFromFlower'))
                transit=next(line for line in pp['lines'] if line['name']=='throughHive')
                self.assertEqual(source.poses[source.paths['throughHive'].points[0]][:2],(46.22,128.8))
                self.assertEqual(transit['endPoint'],{'x':55.9669,'y':45.3394})
                near=next(line for line in pp['lines'] if line['name']=='closeFlowerFromHive')
                self.assertEqual(near['endPoint'],{'x':12,'y':49})
                self.assertEqual(near['heading']['piecewiseHeading']['segments'][0]['endProgress'],.4093)
                alone=load_opmode(PEDRO_DIR/'CloseShootingAloneWithTurret.java',constants)
                a=source.paths['closeShootingFromFlower'];b=alone.paths['closeShootingFromFlower']
                self.assertEqual(source.poses[a.points[0]],(12,49,180))
                self.assertEqual([source.poses[p] for p in a.points[1:]],[alone.poses[p] for p in b.points[1:]])
                self.assertEqual([source.poses[p][2] for p in a.heading['poses']],[alone.poses[p][2] for p in b.heading['poses']])
                if variant.decisions['closeHiveReady']:
                    self.assertLess(names.index('closeShootingFromFlower'),names.index('gardenFromCloseShooting'))
                else:
                    self.assertNotIn('gardenFromCloseShooting',names)
            self.assertEqual(pp['lines'][-1]['endPoint'],{'x':13.,'y':119.})

    def test_partner_turret_routes(self):
        constants=parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding='utf-8')))
        old=load_opmode(PEDRO_DIR/'CloseWithPartner.java',constants)
        new=load_opmode(PEDRO_DIR/'CloseWithPartnerWithTurret.java',constants)
        before=expand(old.commands['autonomousSequence'][1],old)
        after=expand(new.commands['autonomousSequence'][1],new)
        self.assertEqual(len(after),12)
        vision=[v for v in after if v.decisions['useVisionPlan']]
        manual=[v for v in after if not v.decisions['useVisionPlan']]
        self.assertEqual(len(manual),len(before))
        self.assertEqual(len(vision),6)
        for v in vision:
            pp=build_pp(new,v,robot_settings(),new.constants['FEED_SECONDS'])
            names=[line['name'] for line in pp['lines']]
            self.assertEqual(names[0],'gardenintakeFromClose')
            self.assertIn('closeShoot2',names)
            shots=sum(e.kind=='shoot' for e in v.events)
            if v.decisions['partnerConfirmedUp']:
                self.assertIn('flowerNearFromClose',names)
                self.assertNotIn('closeToFarShooting',names)
                self.assertEqual(shots,3 if v.decisions['hasTimeForFinalCloseShot'] else 2)
            else:
                self.assertEqual(names[-2:],['closeToFarShooting','parkingFromFar'])
                self.assertNotIn('flowerNearFromClose',names)
                self.assertEqual(shots,2)
                transit=pp['lines'][-2]
                self.assertEqual(transit['heading']['startDeg'],250)
                self.assertEqual(transit['heading']['endDeg'],117)
        for original,converted in zip(before,manual):
            self.assertEqual(original.decisions,{k:v for k,v in converted.decisions.items() if k!='useVisionPlan'})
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
        variants=[v for v in variants if not v.decisions.get('threeTipAlone',False)]
        self.assertEqual(len(variants),8)
        for v in variants:
            shots=[e for e in v.events if e.kind=='shoot']
            self.assertEqual(len(shots),4)
            self.assertEqual([s.value for s in shots],[.75]*4)
            self.assertEqual(v.events[0].kind,'shoot')
            pp=build_pp(source,v,robot_settings(),source.constants['FEED_SECONDS'])
            retry='GardenRetry' in v.labels
            far='LastShotFar' in v.labels
            vision=v.decisions['useLimelight']
            self.assertEqual(len(pp['lines']),(9 if retry else 7)+(1 if vision and far else 0))
            self.assertEqual(pp['startPoint']['headingDeg'],270)
            self.assertEqual(pp['lines'][0]['waitBeforeMs'],500)
            names=[line['name'] for line in pp['lines']]
            self.assertIn('flowerFar',names)
            self.assertIn('flowerNearFromFar',names)
            if vision and far:
                self.assertEqual(names[-3:],['closeShootingFromFlower','closeToFarShooting','parkingFromFar'])
                fallback=next(line for line in pp['lines'] if line['name']=='closeToFarShooting')
                self.assertEqual(fallback['heading']['startDeg'],250)
                self.assertEqual(fallback['heading']['endDeg'],117)
            else:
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
