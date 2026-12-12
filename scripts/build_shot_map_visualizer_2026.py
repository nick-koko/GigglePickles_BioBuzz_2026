#!/usr/bin/env python3
"""Build a self-contained, read-only view of the current Java shot maps."""
import argparse
import base64
import hashlib
import importlib.util
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEAM = ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
OUTPUT = ROOT / 'scripts/shot_map_visualizer_2026.html'


def scalar(source, name):
    match = re.search(r'public static (?:final )?(?:double|boolean)\s+' + re.escape(name) + r'\s*=\s*([^;]+);', source)
    if not match:
        raise ValueError(f'Missing literal Java setting: {name}')
    text = match[1].strip()
    if text in ('true', 'false'):
        return text == 'true'
    result = float(text)
    if not math.isfinite(result):
        raise ValueError(f'Nonfinite Java setting: {name}')
    return result


def rows(source, constructor, size):
    found = []
    # Anchored active declarations deliberately exclude commented/superseded rows.
    for match in re.finditer(r'^\s*new ' + constructor + r'\(([^)]+)\),?\s*(?://(.*))?$', source, re.M):
        values = [float(value.strip()) for value in match[1].split(',')]
        if len(values) != size or not all(math.isfinite(v) for v in values):
            raise ValueError(f'Invalid {constructor} row')
        found.append(dict(values=values, note=(match[2] or '').strip()))
    if not found:
        raise ValueError(f'No active {constructor} rows found')
    return found


def load_data():
    paths = ['subsystems/shot/ShotTable.java', 'subsystems/shot/PositionAimTable2026.java',
             'pedroPathing/Pickles2026Teleop.java', 'subsystems/ShooterSubsystem2026.java',
             'pedroPathing/Constants.java', 'pedroPathing/CloseShootingAloneWithTurret.java',
             'subsystems/TurretSubsystem2026.java']
    sources = [(TEAM / path).read_text() for path in paths]
    shot, position, teleop, shooter, constants, autonomous, turret = sources
    spec = importlib.util.spec_from_file_location('position_builder', ROOT / 'scripts/build_position_aim_2026.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ledger_text = (ROOT / 'scripts/position_aim_observations_2026.json').read_text()
    points, _ = module.prepare(json.loads(ledger_text))
    anchors = rows(position, 'Point', 3)
    if [a['values'] for a in anchors] != [[p['x'], p['y'], p['target']] for p in points]:
        raise ValueError('Generated aim source is stale; run scripts/build_position_aim_2026.py first')
    for anchor, point in zip(anchors, points):
        anchor['sources'] = [dict(session=s['session'], seq=s['seq'], status=s['status'],
                                  note=s.get('note', ''), originalY=s['y'],
                                  evidenceType=s.get('evidenceType', 'shot_review'), previousAim=s.get('aim')) for s in point['sources']]
    config = {name: scalar(teleop, name) for name in (
        'FLOWER_CENTER_X', 'FLOWER_CENTER_Y', 'RPM_REFERENCE_Y_BELOW', 'RPM_REFERENCE_Y_ABOVE',
        'SHOOT_TARGET_Y_SPLIT', 'SHOOT_TARGET_Y', 'SHOOT_TARGET_Y_ABOVE_SPLIT',
        'MIN_SHOOT_DISTANCE_INCHES', 'MAX_SHOOT_DISTANCE_INCHES',
        'SHOOT_GATE_OPEN_DELAY_SECONDS', 'MAX_SHOOT_TRANSLATION_IPS',
        'MAX_SHOOT_ROTATION_DEGREES_PER_SECOND', 'SHOOT_MOTION_SETTLE_SECONDS',
        'SHOOT_AIM_TOLERANCE_DEGREES', 'SHOOT_RPM_READY_TOLERANCE')}
    config.update(additionalBonusStart=scalar(shot,'ADDITIONAL_RPM_BONUS_START_INCHES'),
                  additionalBonus=scalar(shot,'ADDITIONAL_RPM_BONUS'), distanceBonusStart=scalar(shot,'DISTANCE_RPM_BONUS_START_INCHES'),
                  distanceBonus=scalar(shot,'DISTANCE_RPM_BONUS'), mapEnabled=scalar(shot, 'ENABLED'), tuningMode=scalar(shot, 'TUNING_MODE'),
                  positionEnabled=scalar(position, 'ENABLED'), radius=scalar(position, 'INFLUENCE_RADIUS_INCHES'),
                  fieldYSum=scalar(position, 'FIELD_Y_SUM_INCHES'),
                  singleBallFeeder=scalar(shot, 'SINGLE_BALL_FEEDER_POWER'),
                  singleBallRpmBonus=scalar(shot,'SINGLE_BALL_RPM_BONUS'),
                  teleopMapAimXOffset=scalar(shot,'TELEOP_MAP_AIM_X_OFFSET_INCHES'),
                  elapsedAimEnabled=scalar(shot,'ENABLE_ELAPSED_AIM_X_OFFSET'),
                  elapsedAimOffset=scalar(shot,'ELAPSED_AIM_X_OFFSET_INCHES'),
                  elapsedAimRampSeconds=scalar(shot,'ELAPSED_AIM_RAMP_SECONDS'),
                  sideRpmEnabled=scalar(shot,'ENABLE_SIDE_RPM_CURVES'),rpmFieldYSplit=scalar(shot,'RPM_FIELD_Y_SPLIT_INCHES'),
                  upperRpmPoints=rows(re.search(r'UPPER_RPM_POINTS\s*=\s*\{([\s\S]*?)\};',shot)[1],'RpmPoint',2),
                  lowerRpmPoints=rows(re.search(r'LOWER_RPM_POINTS\s*=\s*\{([\s\S]*?)\};',shot)[1],'RpmPoint',2),
                  positionRpmTrimsEnabled=scalar(shot,'POSITION_RPM_TRIMS_ENABLED'),positionRpmTrims=rows(shot,'PositionRpmTrim',5),
                  lowerLocalRpmEnabled=scalar(shot,'ENABLE_LOWER_LOCAL_RPM_TRIMS'),
                  lowerCenterRpmX=scalar(shot,'LOWER_CENTER_LOCAL_RPM_X'),lowerCenterRpmY=scalar(shot,'LOWER_CENTER_LOCAL_RPM_Y'),lowerCenterRpmTrim=scalar(shot,'LOWER_CENTER_LOCAL_RPM_TRIM'),
                  lowerRightRpmX=scalar(shot,'LOWER_RIGHT_LOCAL_RPM_X'),lowerRightRpmY=scalar(shot,'LOWER_RIGHT_LOCAL_RPM_Y'),lowerRightRpmTrim=scalar(shot,'LOWER_RIGHT_LOCAL_RPM_TRIM'),
                  lowerLocalRpmRadius=scalar(shot,'LOWER_LOCAL_RPM_RADIUS_INCHES'),
                  upperLocalRpmEnabled=scalar(shot,'ENABLE_UPPER_LOCAL_RPM_TRIM'),
                  upperLocalRpmX=scalar(shot,'UPPER_LOCAL_RPM_ROBOT_X'),upperLocalRpmY=scalar(shot,'UPPER_LOCAL_RPM_ROBOT_Y'),
                  upperLocalRpmRadius=scalar(shot,'UPPER_LOCAL_RPM_RADIUS_INCHES'),upperLocalRpmTrim=scalar(shot,'UPPER_LOCAL_RPM_TRIM'),
                  upperLeftLocalRpmEnabled=scalar(shot,'ENABLE_UPPER_LEFT_LOCAL_RPM_TRIM'),
                  upperLeftLocalRpmX=scalar(shot,'UPPER_LEFT_LOCAL_RPM_ROBOT_X'),upperLeftLocalRpmY=scalar(shot,'UPPER_LEFT_LOCAL_RPM_ROBOT_Y'),
                  upperLeftLocalRpmRadius=scalar(shot,'UPPER_LEFT_LOCAL_RPM_RADIUS_INCHES'),upperLeftLocalRpmTrim=scalar(shot,'UPPER_LEFT_LOCAL_RPM_TRIM'),
                  loadSupport=scalar(shooter, 'FEEDING_LOAD_SUPPORT_POWER'),
                  assistCap=scalar(shooter, 'RECOVERY_ASSIST_MAX_POWER'),
                  overspeedTaper=scalar(shooter, 'FEEDING_LOAD_SUPPORT_TAPER_RPM'))
    aim = rows(shot, 'AimPoint', 2)
    shots = rows(shot, 'Shot', 5)
    for group in (aim, shots):
        if any(a['values'][0] >= b['values'][0] for a, b in zip(group, group[1:])):
            raise ValueError('Active calibration rows must be strictly sorted')
    revision = re.search(r'DATA_REVISION = "([^"]+)"', position)[1]
    asset_dir = ROOT / 'scripts/assets/pedro-biobuzz'
    field = json.loads((asset_dir / 'source.json').read_text())
    image_bytes = (asset_dir / 'biobuzz-dark.webp').read_bytes()
    field['imageDataUrl'] = 'data:image/webp;base64,' + base64.b64encode(image_bytes).decode()
    field['licenseText'] = (asset_dir / 'LICENSE').read_text()
    digest = hashlib.sha256(('\n'.join(sources) + ledger_text + json.dumps(field, sort_keys=True)).encode()).hexdigest()[:12]
    start_match=re.search(r'private final Pose start = poseFactory.of\(([^)]+)\)',autonomous)
    if not start_match:raise ValueError('Cannot resolve solo autonomous start pose')
    robot=dict(length=scalar(constants,'ROBOT_FOOTPRINT_LENGTH_INCHES'),
               width=scalar(constants,'ROBOT_FOOTPRINT_WIDTH_INCHES'),includesIntake=True,
               autonStart=[float(v.strip()) for v in start_match[1].split(',')],
               teleopStart=[scalar(teleop,n) for n in ('START_X_INCHES','START_Y_INCHES','START_HEADING_DEGREES')])
    robot['pivotCompensationEnabled']=scalar(turret,'ENABLE_PIVOT_COMPENSATION')
    robot['pivotFromBack']=scalar(constants,'TURRET_PIVOT_FROM_BACK_INCHES')
    robot['pivotForward']=scalar(constants,'TURRET_PIVOT_FORWARD_OF_WHEELBASE_CENTER_INCHES')
    robot['footprintCenterForward']=robot['pivotForward']+robot['length']/2-robot['pivotFromBack']
    robot['pivotLeft']=scalar(constants,'TURRET_PIVOT_LEFT_OF_CENTER_INCHES')
    if robot['length']<=0 or robot['width']<=0:raise ValueError('Robot footprint must be positive')
    rpm_config = ROOT/'scripts/shot_rpm_visual_trial_2026.json'
    rpm_trial = json.loads(rpm_config.read_text()) if rpm_config.exists() else dict(enabled=False)
    rpm_backup = ROOT/'scripts/shot_rpm_before_visual_trial_20261206.json'
    if rpm_backup.exists():
        rpm_trial['previousRows'] = json.loads(rpm_backup.read_text())['rows']
    return dict(shots=shots, aim=aim, anchors=anchors, config=config, revision=revision,
                snapshot=digest, sourceFiles=paths, fieldGeometry=field, rpmVisualTrial=rpm_trial, robotGeometry=robot,
                goalVisualTrial=dict(json.loads((ROOT/'scripts/goal_visual_trial_2026.json').read_text()),
                                     fieldTrims=rows(position,'FieldAimTrim',5),fieldTrimsEnabled=scalar(position,'FIELD_AIM_TRIMS_ENABLED'),
                                     lowerLocalAimEnabled=scalar(position,'LOWER_LOCAL_AIM_ENABLED'),
                                     lowerLocalAimX=scalar(position,'LOWER_LOCAL_AIM_ROBOT_X'),lowerLocalAimY=scalar(position,'LOWER_LOCAL_AIM_ROBOT_Y'),
                                     lowerLocalAimRadius=scalar(position,'LOWER_LOCAL_AIM_RADIUS_INCHES'),lowerLocalAimOffset=scalar(position,'LOWER_LOCAL_AIM_X_OFFSET'),
                                     mirrorLowerRightLocalAimToUpper=scalar(position,'MIRROR_LOWER_RIGHT_LOCAL_AIM_TO_UPPER'),
                                     upperRightLocalAimOffset=scalar(position,'UPPER_RIGHT_LOCAL_AIM_X_OFFSET'),
                                     lowerRightLocalAimEnabled=scalar(position,'LOWER_RIGHT_LOCAL_AIM_ENABLED'),
                                     lowerRightLocalAimX1=scalar(position,'LOWER_RIGHT_LOCAL_AIM_X1'),lowerRightLocalAimY1=scalar(position,'LOWER_RIGHT_LOCAL_AIM_Y1'),
                                     lowerRightLocalAimX2=scalar(position,'LOWER_RIGHT_LOCAL_AIM_X2'),lowerRightLocalAimY2=scalar(position,'LOWER_RIGHT_LOCAL_AIM_Y2'),
                                     lowerRightLocalAimRadius=scalar(position,'LOWER_RIGHT_LOCAL_AIM_RADIUS_INCHES'),lowerRightLocalAimOffset=scalar(position,'LOWER_RIGHT_LOCAL_AIM_X_OFFSET'),
                                     upperCenterLocalAimEnabled=scalar(position,'UPPER_CENTER_LOCAL_AIM_ENABLED'),
                                     upperCenterLocalAimX=scalar(position,'UPPER_CENTER_LOCAL_AIM_ROBOT_X'),upperCenterLocalAimY=scalar(position,'UPPER_CENTER_LOCAL_AIM_ROBOT_Y'),
                                     upperCenterLocalAimRadius=scalar(position,'UPPER_CENTER_LOCAL_AIM_RADIUS_INCHES'),upperCenterLocalAimOffset=scalar(position,'UPPER_CENTER_LOCAL_AIM_X_OFFSET'),
                                     upperLocalAimEnabled=scalar(position,'UPPER_LOCAL_AIM_ENABLED'),
                                     upperLocalAimX=scalar(position,'UPPER_LOCAL_AIM_ROBOT_X'),upperLocalAimY=scalar(position,'UPPER_LOCAL_AIM_ROBOT_Y'),
                                     upperLocalAimRadius=scalar(position,'UPPER_LOCAL_AIM_RADIUS_INCHES'),upperLocalAimOffset=scalar(position,'UPPER_LOCAL_AIM_X_OFFSET'),
                                     enabled=json.loads(ledger_text).get('enable_visual_trials', False),
                                     enforceContinuous=scalar(position,'ENFORCE_VISUAL_INTERIOR'),
                                     farSide=scalar(position,'VISUAL_AIM_FOR_FAR_SIDE'),
                                     targetBlend=scalar(position,'VISUAL_TARGET_BLEND'),
                                     cornerAimEnabled=scalar(position,'NEAR_CORNER_AIM_ENABLED'),
                                     cornerAimOffset=scalar(position,'NEAR_CORNER_AIM_X_OFFSET'),
                                     upperAimEnabled=scalar(position,'UPPER_RIGHT_AIM_ENABLED'),
                                     upperAimOffset=scalar(position,'UPPER_RIGHT_AIM_X_OFFSET'),
                                     wallLeftEnabled=scalar(position,'UPPER_WALL_LEFT_AIM_ENABLED'),
                                     wallLeftOffset=scalar(position,'UPPER_WALL_LEFT_AIM_X_OFFSET'),
                                     wallMinX=scalar(position,'UPPER_WALL_AIM_MIN_X'),wallMaxX=scalar(position,'UPPER_WALL_AIM_MAX_X'),
                                     wallMinY=scalar(position,'UPPER_WALL_AIM_MIN_Y'),wallMaxY=scalar(position,'UPPER_WALL_AIM_MAX_Y'),
                                     wallFade=scalar(position,'UPPER_WALL_AIM_FADE_INCHES'),
                                     lowerCornerEnabled=scalar(position,'LOWER_CORNER_AIM_ENABLED'),lowerCornerTargetX=scalar(position,'LOWER_CORNER_TARGET_X'),
                                     lowerCornerRobotX=scalar(position,'LOWER_CORNER_ROBOT_X'),lowerCornerRobotY=scalar(position,'LOWER_CORNER_ROBOT_Y'),lowerCornerRadius=scalar(position,'LOWER_CORNER_RADIUS_INCHES'),
                                     upperCornerEnabled=scalar(position,'UPPER_CORNER_AIM_ENABLED'),
                                     upperCornerTargetX=scalar(position,'UPPER_CORNER_TARGET_X'),
                                     upperCornerRobotX=scalar(position,'UPPER_CORNER_ROBOT_X'),upperCornerRobotY=scalar(position,'UPPER_CORNER_ROBOT_Y'),
                                     upperCornerRadius=scalar(position,'UPPER_CORNER_RADIUS_INCHES'),
                                     lowerWallEnabled=scalar(position,'LOWER_WALL_RIGHT_AIM_ENABLED'),lowerWallOffset=scalar(position,'LOWER_WALL_RIGHT_AIM_X_OFFSET'),
                                     lowerWallMinX=scalar(position,'LOWER_WALL_RIGHT_MIN_X'),lowerWallMaxY=scalar(position,'LOWER_WALL_RIGHT_MAX_Y'),
                                     lowerWallFade=scalar(position,'LOWER_WALL_RIGHT_FADE_INCHES'),
                                     cornerInset=scalar(position,'VISUAL_CORNER_INSET_INCHES'),
                                     sideTransition=scalar(position,'VISUAL_SIDE_TRANSITION_INCHES'),
                                     interior_x_min=scalar(position,'VISUAL_INTERIOR_MIN_X'),
                                     interior_x_max=scalar(position,'VISUAL_INTERIOR_MAX_X'),
                                     lower_slice_y=scalar(position,'VISUAL_LOWER_SLICE_Y'),
                                     upper_slice_y=scalar(position,'VISUAL_UPPER_SLICE_Y')))


def build():
    data = json.dumps(load_data(), separators=(',', ':'), ensure_ascii=True).replace('</', '<\\/')
    template = (ROOT / 'scripts/templates/shot_map_visualizer_2026.html').read_text()
    script = (ROOT / 'scripts/shot_map_visualizer_2026.js').read_text()
    return template.replace('/*__SHOT_DATA__*/', 'const SHOT_MAP_DATA = ' + data + ';\n' + script)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Fail when the saved view is stale')
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args()
    content = build()
    if args.check:
        if not args.output.exists() or args.output.read_text() != content:
            raise SystemExit('Shot map visualizer is stale; regenerate it')
        print('Shot map visualizer is current.')
    else:
        args.output.write_text(content)
        print(f'Created {args.output}')


if __name__ == '__main__':
    main()
