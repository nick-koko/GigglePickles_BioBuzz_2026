#!/usr/bin/env python3
"""Export the garden-first turret auto and its source-default endpoint review.

Draws field coordinates and symbolic direction markers, not measured robot
footprints or ball trajectories. Robot software and tuning are never modified.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from export_pp_2026 import (PEDRO_DIR, SHOT_CONTROLLER, REPO_ROOT, build_pp, expand,
                           load_opmode, parse_constants, robot_settings, strip_comments, eval_number)


def wrap(angle):
    return (angle+180)%360-180


def review_data():
    files={name:PEDRO_DIR/name for name in ['CloseShootingAloneWithTurret.java','Pickles2026Teleop.java']}
    subsystem=PEDRO_DIR.parent/'subsystems'
    files.update({name:subsystem/name for name in ['AutonomousShooterRpm2026.java','TurretSubsystem2026.java','ShotSequenceController2026.java']})
    text={name:strip_comments(p.read_text(encoding='utf-8')) for name,p in files.items()}
    defaults=parse_constants(text['AutonomousShooterRpm2026.java'])
    shared=parse_constants(text['ShotSequenceController2026.java'])
    src=load_opmode(files['CloseShootingAloneWithTurret.java'],shared)
    tele=parse_constants(text['Pickles2026Teleop.java'])
    turret=parse_constants(text['TurretSubsystem2026.java'])
    import re
    def fixed(name):
        expr=re.search(r'\b'+name+r'\s*=\s*([^;]+);',text['CloseShootingAloneWithTurret.java']).group(1)
        return eval_number(expr.replace('AutonomousShooterRpm2026.',''),defaults)
    fixed_low=fixed('SHOOTER_FLYWHEEL_RPM_Low')
    fixed_far=fixed('SHOOTER_FLYWHEEL_RPM_FAR')
    fixed_close=fixed('SHOOTER_FLYWHEEL_RPM_CLOSE')
    def flag(name,source):
        return re.search(r'\b'+name+r'\s*=\s*(true|false)\s*;',source).group(1)=='true'
    regression_enabled=flag('USE_DISTANCE_BASED_RPM',text['CloseShootingAloneWithTurret.java'])
    first_override=flag('USE_FIRST_SHOT_LOW_RPM_OVERRIDE',text['CloseShootingAloneWithTurret.java'])
    if flag('USE_SHOT_TABLE',text['Pickles2026Teleop.java']):
        raise ValueError('Shot-table aim offsets require a table-aware review; do not export nominal aim as actual aim')
    # Each intake's fixed request is the previous volley's command. The next
    # shot's fixed target is selected only after collection completes.
    stops=[(1,'Opening shot','SHOT',src.paths['gardenintakeFromClose'].points[0],fixed_low),
           (2,'Garden pickup','INTAKE',src.paths['gardenintakeFromClose'].points[-1],fixed_low),
           (3,'Far shot after garden','SHOT',src.paths['gardenToFarShooting'].points[-1],fixed_far),
           (4,'Far flower pickup','INTAKE',src.paths['flowerFar'].points[-1],fixed_far),
           (5,'Far shot after flower','SHOT',src.paths['farShootingFromFlower'].points[-1],fixed_far),
           (6,'Close flower pickup','INTAKE',src.paths['flowerNearFromFar'].points[-1],fixed_far),
           (7,'Close shot after flower','SHOT',src.paths['closeShootingFromFlower'].points[-1],fixed_close)]
    rows=[]
    for step,label,kind,pose,fixed_rpm in stops:
        x,y,heading=src.poses[pose]
        aim_x=tele['SHOOT_TARGET_X_AFTER'] if x>tele['SHOOT_TARGET_X_SPLIT'] else tele['SHOOT_TARGET_X']
        aim_y=tele['SHOOT_TARGET_Y_ABOVE_SPLIT'] if y>tele['SHOOT_TARGET_Y_SPLIT'] else tele['SHOOT_TARGET_Y']
        ref_y=tele['RPM_REFERENCE_Y_ABOVE'] if y>tele['FLOWER_CENTER_Y'] else tele['RPM_REFERENCE_Y_BELOW']
        distance=math.hypot(tele['FLOWER_CENTER_X']-x,ref_y-y)
        regression=tele['REGRESSION_RPM_INTERCEPT']+tele['REGRESSION_RPM_PER_INCH']*distance
        bearing=math.degrees(math.atan2(aim_y-y,aim_x-x))%360
        relative=wrap(turret['ROBOT_FRONT_RELATIVE_SIGN']*wrap(bearing-heading)
                      +turret['ROBOT_FRONT_TO_TURRET_ZERO_OFFSET_DEGREES'])
        reachable=turret['MIN_ANGLE_DEGREES']<=relative<=turret['MAX_ANGLE_DEGREES']
        if not reachable:raise ValueError(f'{label}: requested aim outside turret travel; diagram must show clamping explicitly')
        rows.append(dict(step=step,label=label,kind=kind,pose=pose,x=x,y=y,
                         intake_direction_deg=heading%360,shooting_direction_deg=bearing,
                         turret_relative_deg=relative,aim_x=aim_x,aim_y=aim_y,
                         regression_reference_x=tele['FLOWER_CENTER_X'],regression_reference_y=ref_y,
                         regression_distance_in=distance,fixed_command_rpm=fixed_rpm,
                         raw_regression_rpm=regression,regression_minus_fixed_rpm=regression-fixed_rpm,
                         regression_mode_command_rpm=fixed_low if step==1 and first_override else regression))
    manifest=dict(opmode=src.name,settings_basis='Checked-in Java source defaults, not runtime Panels values or measured motor RPM',
                  route='opening shot -> garden -> far shot -> far flower -> far shot -> close flower -> close shot -> park',
                  equation=dict(intercept=tele['REGRESSION_RPM_INTERCEPT'],slope=tele['REGRESSION_RPM_PER_INCH']),
                  regression_enabled=regression_enabled,first_shot_override_enabled=first_override,
                  notes=['Intake arrow follows chassis heading; 0 degrees is +X, 90 degrees is +Y.',
                         'Turret zero faces 180 degrees behind the intake. Shooting arrow follows the selected hive aim point.',
                         'RPM regression uses its own reference point; aim-point adjustments do not change that distance.',
                         f'USE_DISTANCE_BASED_RPM={regression_enabled}; USE_FIRST_SHOT_LOW_RPM_OVERRIDE={first_override}.',
                         'Intake rows show the running flywheel target; no shot is commanded at those locations.',
                         'No shot table, operator trim or motion compensation is applied by the autonomous regression helper.',
                         'PP waits approximate command departure timing; RPM/aim/gate waits, endAfter limits and path tracking physics are not simulated.',
                         'PP files omit the exporter legacy-season goal polygons. Symbolic robot markers and inherited visualizer size settings are not measured collision clearance.'],
                  sources={name:dict(path=str(p.relative_to(REPO_ROOT)),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for name,p in files.items()},
                  stops=rows)
    return src,manifest


def bezier(src,name,ts):
    points=np.array([src.poses[p][:2] for p in src.paths[name].points]);n=len(points)-1
    return sum(math.comb(n,i)*((1-ts)**(n-i)*ts**i)[:,None]*p for i,p in enumerate(points))


def draw(src,data,out):
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'svg.fonttype':'none'})
    fig=plt.figure(figsize=(17,10.5),facecolor='white')
    grid=fig.add_gridspec(1,2,width_ratios=[1.15,1],left=.045,right=.985,top=.90,bottom=.15,wspace=.08)
    ax=fig.add_subplot(grid[0,0]);detail=fig.add_subplot(grid[0,1]);detail.axis('off')
    ax.set_aspect('equal');ax.set_xlim(-4,148);ax.set_ylim(-5,149)
    ax.set_xticks(np.arange(0,145,24));ax.set_yticks(np.arange(0,145,24))
    ax.set_xlabel('X (inches)  ->');ax.set_ylabel('Y (inches)  ->')
    ax.grid(color='#e6e9ed',lw=.7);ax.plot([0,144,144,0,0],[0,0,144,144,0],color='#717985',lw=1)
    ax.axhline(72,color='#b4bbc4',lw=1,ls=':');ax.text(142,74,'Y = 72',ha='right',color='#667080',fontsize=9)
    route=['gardenintakeFromClose','gardenToFarShooting','flowerFar','farShootingFromFlower',
           'flowerNearFromFar','closeShootingFromFlower','parking']
    for i,name in enumerate(route):
        xy=bezier(src,name,np.linspace(0,1,201));ax.plot(xy[:,0],xy[:,1],color='#8c94a0',lw=1.5,ls='--' if i==3 else '-',alpha=.9,zorder=2)
        sample=bezier(src,name,np.array([.51,.56]));ax.annotate('',xy=sample[1],xytext=sample[0],
            arrowprops=dict(arrowstyle='-|>',color='#8c94a0',lw=1.2),zorder=3)
    for name in ['gardenBackup','gardenReturn']:
        xy=bezier(src,name,np.linspace(0,1,41));ax.plot(xy[:,0],xy[:,1],color='#a67c52',lw=2,ls=':',zorder=3)
    intake_color='#007f74';shoot_color='#bf453b'
    grouped=[('1',data['stops'][0]),('2',data['stops'][1]),('3 / 5',data['stops'][2]),
             ('4',data['stops'][3]),('6',data['stops'][5]),('7',data['stops'][6])]
    offsets={'1':(8,-1),'2':(-2,12),'3 / 5':(-17,3),'4':(7,7),'6':(-10,10),'7':(-8,8)}
    for tag,row in grouped:
        x,y=row['x'],row['y'];h=math.radians(row['intake_direction_deg']);b=math.radians(row['shooting_direction_deg'])
        u=np.array([math.cos(h),math.sin(h)]);v=np.array([-u[1],u[0]])
        body=np.array([np.array([x,y])+a*u+c*v for a,c in [(3,2),(-3,2),(-3,-2),(3,-2),(3,2)]])
        ax.plot(body[:,0],body[:,1],color='#434b57',lw=1,zorder=5)
        for angle,length,color in [(h,8,intake_color),(b,12,shoot_color)]:
            ax.annotate('',xy=(x+length*math.cos(angle),y+length*math.sin(angle)),xytext=(x,y),
                        arrowprops=dict(arrowstyle='-|>',lw=2,color=color,mutation_scale=14),zorder=6)
        dx,dy=offsets[tag];ax.text(x+dx,y+dy,tag,ha='center',va='center',fontsize=11,fontweight='bold',color='#202936',
                                 bbox=dict(facecolor='white',edgecolor='#cfd4da',boxstyle='round,pad=.25'),zorder=7)
    for row,label in [(data['stops'][0],'Near aim'),(data['stops'][2],'Far aim')]:
        x,y=row['aim_x'],row['aim_y'];ax.scatter([x],[y],s=70,marker='x',color=shoot_color,zorder=7)
        ax.text(x+4,y,label,va='center',color=shoot_color,fontsize=10)
    park=src.poses['parking'];ax.scatter([park[0]],[park[1]],s=35,color='#667080');ax.text(park[0]+3,park[1]+2,'Park',fontsize=10,color='#667080')
    ax.legend(handles=[Line2D([0],[0],color=intake_color,lw=2,label='Intake / chassis front'),
                       Line2D([0],[0],color=shoot_color,lw=2,label='Turret shooting direction'),
                       Line2D([0],[0],color='#8c94a0',lw=1.5,label='Path travel; dotted = garden retry')],
              loc='upper right',frameon=False,fontsize=9)
    detail.text(0,1.01,'Endpoint directions and RPM commands',fontsize=15,weight='bold',transform=detail.transAxes)
    for i,(tag,row) in enumerate(grouped):
        ypos=.93-i*.148
        label='Far shots after garden / far flower' if tag=='3 / 5' else row['label']
        detail.text(0,ypos,f'{tag}   {label}',fontsize=12,weight='bold',transform=detail.transAxes)
        detail.text(0,ypos-.032,f"({row['x']:.3f}, {row['y']:.3f}) in   |   Intake {row['intake_direction_deg']:.0f}°   |   Shoot {row['shooting_direction_deg']:.1f}°",fontsize=10.5,transform=detail.transAxes)
        detail.text(0,ypos-.062,f"Turret relative to rear zero: {row['turret_relative_deg']:+.1f}°",fontsize=10.5,transform=detail.transAxes,color='#465364')
        suffix='*' if tag=='1' and data['first_shot_override_enabled'] else ''
        detail.text(0,ypos-.096,f"Fixed {row['fixed_command_rpm']:.0f} RPM    |    Raw regression {row['raw_regression_rpm']:.0f}{suffix} RPM    |    Δ {row['regression_minus_fixed_rpm']:+.0f}",fontsize=11,transform=detail.transAxes)
    fig.suptitle('CloseShootingAloneWithTurret — route and shooting review',fontsize=19,y=.975,weight='bold')
    fig.text(.5,.93,'1 Shoot stationary  →  2 Garden  →  3 Far shot  →  4 Far flower  →  5 Far shot  →  6 Close flower  →  7 Close shot  →  Park',ha='center',fontsize=11)
    eq=data['equation'];near=data['stops'][0];far=data['stops'][2]
    fig.text(.055,.085,f"Raw regression = {eq['intercept']:.0f} + {eq['slope']:g} × distance (in). Reference: ({near['regression_reference_x']:g}, {near['regression_reference_y']:g}) near; ({far['regression_reference_x']:g}, {far['regression_reference_y']:g}) far.",fontsize=10.5)
    first_note=f"* First-shot override keeps {near['fixed_command_rpm']:.0f} RPM even when regression is enabled. " if data['first_shot_override_enabled'] else ''
    fig.text(.055,.057,first_note+'Intake rows show the running target; they are not shots.',fontsize=10.5)
    fig.text(.055,.029,'Source defaults, not Panels or measured RPM. Directions are at endpoints; robot symbols are not a collision-clearance model.',fontsize=10,color='#546171')
    stem=out/'CloseShootingAloneWithTurret_Review'
    fig.savefig(stem.with_suffix('.png'),dpi=180,facecolor='white');fig.savefig(stem.with_suffix('.svg'),facecolor='white');plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--outdir',type=Path,default=REPO_ROOT/'pedro_paths')
    a=p.parse_args();a.outdir.mkdir(parents=True,exist_ok=True)
    src,data=review_data();variants=expand(src.commands['autonomousSequence'][1],src)
    data['exports']=[]
    for variant in variants:
        pp=build_pp(src,variant,robot_settings(),src.constants['FEED_SECONDS'])
        pp['shapes']=[] # Legacy exporter polygons describe last season, not this field.
        name=src.name+'__'+('_'.join(variant.labels) or 'Default')+'.pp'
        (a.outdir/name).write_text(json.dumps(pp,indent=2)+'\n',encoding='utf-8')
        data['exports'].append(dict(file=name,paths=[line['name'] for line in pp['lines']]))
    (a.outdir/'CloseShootingAloneWithTurret_Review.json').write_text(json.dumps(data,indent=2)+'\n',encoding='utf-8')
    draw(src,data,a.outdir)
    for row in data['stops']:
        print(f"{row['step']} {row['label']}: intake {row['intake_direction_deg']:.1f}, shoot {row['shooting_direction_deg']:.1f}, turret {row['turret_relative_deg']:+.1f}; fixed {row['fixed_command_rpm']:.0f}, raw regression {row['raw_regression_rpm']:.1f}")
    print('Wrote',a.outdir)


if __name__=='__main__':main()
