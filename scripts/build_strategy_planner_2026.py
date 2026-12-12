#!/usr/bin/env python3
"""Build the one-file offline student strategy planner. No robot settings are changed."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import re
import zipfile

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / 'scripts/templates/strategy_planner_2026.html'
SCRIPT = ROOT / 'scripts/strategy_planner_2026.js'
OUTPUT = ROOT / 'scripts/strategy_planner_2026.html'
README = ROOT / 'scripts/StrategyPlanner_2026_README.md'
BRIEFING_DATE = '2026-12-12'


def load_data():
    asset = ROOT / 'scripts/assets/pedro-biobuzz'
    field = json.loads((asset / 'source.json').read_text())
    field['imageDataUrl'] = 'data:image/webp;base64,' + base64.b64encode((asset / 'biobuzz-dark.webp').read_bytes()).decode()
    field['licenseText'] = (asset / 'LICENSE').read_text()
    field['noticeText'] = (asset / 'NOTICE').read_text()
    auton = {}
    for key, filename, note in (
        ('solo', 'CloseShootingAloneWithTurret', 'Use the agreed standard solo / 2.5-tip plan. Confirm the Limelight recovery choice; do not accidentally select the separate Three Tip Alone trial.'),
        ('eight', 'CloseWithPartnerWithTurret', 'Confirm the partner-eight commitment and the camera-based help/recovery behavior with the coach.'),
        ('preloads', 'FarWithPartnerWithTurret', 'Confirm partner-preloads-only mode (D-pad Up in the current routine) and the opening delay before Play.'),
    ):
        source = ROOT / f'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/{filename}.java'
        match = re.search(r'@Autonomous\s*\(\s*name\s*=\s*"([^"]+)"', source.read_text())
        if not match:
            raise ValueError(f'Cannot resolve Driver Station name: {filename}')
        auton[key] = dict(label=match[1], source=str(source.relative_to(ROOT)), initNote=note)
    data = dict(version=1, builtDate=BRIEFING_DATE, manualVersion='TU13', field=field, auton=auton)
    payload = TEMPLATE.read_text() + SCRIPT.read_text() + json.dumps(data, sort_keys=True)
    data['revision'] = hashlib.sha256(payload.encode()).hexdigest()[:12]
    return data


def build():
    # Keep JSON safe inside a script element even if future source metadata contains '</script>'.
    payload = json.dumps(load_data(), ensure_ascii=False, separators=(',', ':')).replace('<', '\\u003c')
    script = SCRIPT.read_text()
    if '</script' in script.lower():
        raise ValueError('JavaScript contains an unsafe closing script tag')
    return TEMPLATE.read_text().replace('/*__STRATEGY_DATA__*/', f'const STRATEGY_DATA = {payload};').replace('/*__STRATEGY_SCRIPT__*/', script)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--zip', action='store_true', help='Create a portable HTML + instructions bundle')
    args = parser.parse_args()
    content = build()
    if args.check:
        if not OUTPUT.exists() or OUTPUT.read_text() != content:
            raise SystemExit('Offline strategy planner is stale; rebuild it')
        print('Offline strategy planner is current.')
    else:
        OUTPUT.write_text(content)
        print(f'Created {OUTPUT} ({len(content.encode()):,} bytes)')
    if args.zip:
        target = ROOT / 'scripts/Pickles_Strategy_Planner_2026_Offline.zip'
        with zipfile.ZipFile(target, 'w', compression=zipfile.ZIP_DEFLATED) as bundle:
            bundle.writestr('Pickles_Strategy_Planner_2026.html', content)
            bundle.write(README, 'START_HERE.md')
        print(f'Created {target}')


if __name__ == '__main__':
    main()
