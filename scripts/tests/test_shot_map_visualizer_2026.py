"""Parser/build and actual Java-table parity for the standalone shot-map explorer."""
import importlib.util
import json
import math
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('shot_visualizer', ROOT / 'scripts/build_shot_map_visualizer_2026.py')
builder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)


class ShotMapVisualizerTest(unittest.TestCase):
    def test_parser_excludes_old_comments(self):
        source = '// new Shot(1,2,3,4,5),\n new Shot(2,3000,.4,.4,.3), // active\n'
        self.assertEqual(builder.rows(source, 'Shot', 5)[0]['values'], [2,3000,.4,.4,.3])
        self.assertEqual(len(builder.rows(source, 'Shot', 5)), 1)
        with self.assertRaises(ValueError):
            builder.scalar('public static double A = 1 + 2;', 'A')

    def test_snapshot_and_unique_controls(self):
        content = builder.build()
        self.assertEqual(builder.OUTPUT.read_text(), content)
        self.assertNotIn('/*__SHOT_DATA__*/', content)
        import re
        ids = re.findall(r'\bid="([^"]+)"', content.split('<script>')[0])
        self.assertEqual(len(ids), len(set(ids)))
        self.assertLess(len(content), 1_000_000)

    def test_pedro_field_geometry(self):
        data = builder.load_data()
        data['config']['teleopMapAimXOffset'] = 0
        data['config']['elapsedAimEnabled'] = False
        field = data['fieldGeometry']
        self.assertEqual(field['fieldSizeInches'], 141.5)
        self.assertEqual(field['imageTileSpanInches'], 144)
        self.assertEqual(field['imageOverhangInches'], 1.25)
        self.assertEqual(field['fieldSizeInches']+2*field['imageOverhangInches'],field['imageTileSpanInches'])
        self.assertTrue(field['imageDataUrl'].startswith('data:image/webp;base64,'))
        self.assertEqual(data['config']['fieldYSum'],144, 'Field artwork must not alter robot mirroring')
        self.assertIn('Apache License', field['licenseText'])

    def test_robot_footprint_and_default_pose_match_autonomous(self):
        robot=builder.load_data()['robotGeometry']
        self.assertEqual(robot['length'],17.5)
        self.assertEqual(robot['width'],12.75)
        self.assertTrue(robot['includesIntake'])
        self.assertEqual(robot['pivotFromBack'],8.25)
        self.assertEqual(robot['pivotForward'],1.5)
        self.assertEqual(robot['footprintCenterForward'],2.0)
        self.assertEqual(robot['pivotLeft'],0)
        self.assertEqual(robot['teleopStart'],robot['autonStart'])
        # Wheelbase pose and full-footprint center are different reference points.
        self.assertAlmostEqual(robot['footprintCenterForward']-robot['length']/2+robot['pivotFromBack'],robot['pivotForward'])

    def test_continuous_constraint_covers_unrecorded_positions(self):
        if not shutil.which('node'):self.skipTest('Node required')
        with tempfile.TemporaryDirectory() as temp:
            data=Path(temp)/'data.json';data.write_text(json.dumps(builder.load_data()))
            script="""const d=require(process.argv[1]);d.goalVisualTrial.enforceContinuous=true;d.goalVisualTrial.targetBlend=1;d.goalVisualTrial.cornerAimEnabled=false;d.goalVisualTrial.upperAimEnabled=false;d.goalVisualTrial.wallLeftEnabled=false;d.goalVisualTrial.upperCornerEnabled=false;d.goalVisualTrial.lowerCornerEnabled=false;d.goalVisualTrial.lowerWallEnabled=false;d.goalVisualTrial.fieldTrimsEnabled=false;const m=require(process.argv[2]).createShotMapModel(d);
let n=0;for(let x=0;x<=144;x+=2)for(let y=0;y<=144;y+=2){let s=m.solution(x,y),g=m.guide(x,y,s.aimX,s.aimY);if(!g.inside)throw Error('Guide miss '+x+','+y);n++;}console.log(n);"""
            result=subprocess.run(['node','-e',script,str(data),str(ROOT/'scripts/shot_map_visualizer_2026.js')],check=True,capture_output=True,text=True)
            self.assertEqual(int(result.stdout),5329)

    def test_offline_controls(self):
        if not shutil.which('node'):
            self.skipTest('Node required for control-wiring checks')
        with tempfile.TemporaryDirectory() as temp:
            data = Path(temp) / 'data.json'
            data.write_text(json.dumps(builder.load_data()))
            subprocess.run(['node', str(ROOT/'scripts/tests/check_shot_map_visualizer_2026.js'), str(data)], check=True, capture_output=True)

    def test_model_matches_compiled_java_tables(self):
        classes = ROOT/'TeamCode/build/intermediates/javac/debug/compileDebugJavaWithJavac/classes'
        java_home = Path(os.environ.get('JAVA_HOME', '/Applications/Android Studio.app/Contents/jbr/Contents/Home'))
        java,javac = java_home/'bin/java',java_home/'bin/javac'
        if not classes.exists() or not java.exists() or not javac.exists() or not shutil.which('node'):
            self.skipTest('Compile TeamCode first; Java/Node required for cross-language parity')
        data = builder.load_data()
        data['config']['teleopMapAimXOffset'] = 0
        data['config']['elapsedAimEnabled'] = False
        cases = [(float(x),float(y),float(d)) for x in range(0,145,12) for y in (0,12,36,60,71.999999,72,72.000001,84,108,132,144) for d in (0,48.5,80)]
        cases += [(p['values'][0],y,math.hypot(data['config']['FLOWER_CENTER_X']-p['values'][0],(60 if y<=72 else 84)-y)) for p in data['anchors'] for y in (p['values'][1],144-p['values'][1])]
        cases += [(60.,12.,row['values'][0]) for row in data['shots']]
        cases += [(row['values'][0]+dx,row['values'][1]+dy,58.) for row in data['goalVisualTrial']['fieldTrims']+data['config']['positionRpmTrims'] for dx,dy in [(0,0),(.5,0),(0,.5)]]
        cases += [(94.8,15.315,58.),(86.937,10.965,58.),(97.8,15.315,58.),(90.8685,13.14,58.),(94.8,128.685,58.),(86.937,133.035,58.),(97.8,128.685,58.),(61.8726,133.7787,58.),(64.8726,133.7787,58.),(62.665,8.035,52.033291746726924),(92.9981,14.6821,56.05877865258929),(95.9981,14.6821,57.87551523762013)]
        harness='''import java.util.*; import org.firstinspires.ftc.teamcode.subsystems.shot.*;
public class VisualizerParity { public static void main(String[] args) { Scanner in=new Scanner(System.in);in.useLocale(Locale.US);
while(in.hasNextDouble()){double x=in.nextDouble(),y=in.nextDouble(),d=in.nextDouble();ShotTable.Solution s=ShotTable.lookupDistance(d);
PositionAimTable2026.ConstrainedTarget t=PositionAimTable2026.constrainTarget(x,y,ShotTable.lookupAimX(x,y).targetX,y>72?84:60);
System.out.printf(Locale.US,"%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g%n",ShotTable.lookupAimX(x,y).targetX,s.flywheelRpm,s.intakePower,s.transferPower,s.feederPower,t.targetX,t.targetY,ShotTable.lookupPositionRpmTrim(x,y),ShotTable.lookupDistance(d,y).flywheelRpm);}}}'''
        with tempfile.TemporaryDirectory() as temp:
            temp=Path(temp);(temp/'VisualizerParity.java').write_text(harness)
            subprocess.run([str(javac),'-cp',str(classes),'-d',str(temp),str(temp/'VisualizerParity.java')],check=True,capture_output=True)
            actual=subprocess.run([str(java),'-cp',str(temp)+os.pathsep+str(classes),'VisualizerParity'],input='\n'.join(' '.join(map(str,c)) for c in cases),text=True,capture_output=True,check=True)
            (temp/'data.json').write_text(json.dumps(data));(temp/'cases.json').write_text(json.dumps(cases))
            visual=json.loads(subprocess.run(['node',str(ROOT/'scripts/tests/check_shot_map_visualizer_2026.js'),str(temp/'data.json'),str(temp/'cases.json')],check=True,capture_output=True,text=True).stdout)
            java_rows=[list(map(float,line.split())) for line in actual.stdout.splitlines()]
            self.assertEqual(len(java_rows),len(visual))
            for i,(expected,observed) in enumerate(zip(java_rows,visual)):
                for a,b in zip(expected,observed):
                    self.assertAlmostEqual(a,b,places=8,msg=f'Java mismatch at {cases[i]}')


if __name__ == '__main__':
    unittest.main()
