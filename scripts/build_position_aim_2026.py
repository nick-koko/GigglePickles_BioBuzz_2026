#!/usr/bin/env python3
"""Rebuild reviewed aim anchors and their audit; never infer success from an unreviewed log."""
import argparse
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'scripts/position_aim_observations_2026.json'
JAVA = ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shot/PositionAimTable2026.java'
REPORT = ROOT / 'scripts/PositionAim_2026_review.md'
START = '    // GENERATED POINTS BEGIN: scripts/build_position_aim_2026.py\n'
END = '    // GENERATED POINTS END'


def distance(a, b):
    return math.hypot(a['x'] - b['x'], a['cy'] - b['cy'])


def prepare(data):
    observations = data['observations']
    seen = set()
    for row in observations:
        identity = (row['session'], row['seq'])
        if identity in seen:
            raise ValueError(f'Duplicate observation {identity}')
        seen.add(identity)
        for key in ('x', 'y', 'cy', 'desiredAim'):
            if not math.isfinite(row[key]):
                raise ValueError(f'Nonfinite {key}: {identity}')
        if abs(row['cy'] - min(row['y'], 144 - row['y'])) > 1e-8:
            raise ValueError(f'Invalid folded Y: {identity}')
    eligible = []
    dispositions = {}
    for row in observations:
        identity = (row['session'], row['seq'])
        drift = row.get('maxFeedPoseDriftInches')
        if row.get('evidenceType') == 'visual_trial':
            if row['status'] != 'approved_adjustment' or not row.get('note'):
                raise ValueError('Visual trials need an explicit adjustment and rationale')
            if data.get('enable_visual_trials', False):
                eligible.append(row)
            else:
                dispositions[identity] = 'visual trial disabled'
            continue
        if row['status'] in ('confirmed', 'approved_adjustment', 'candidate'):
            if drift is None or drift > data['maximum_training_drift_inches']:
                dispositions[identity] = 'stationary retest needed'
            else:
                eligible.append(row)
        else:
            dispositions[identity] = row['status']
    # Explicitly prioritized trials replace older local evidence before conflict screening.
    # Unapproved candidates and rejected/moving trials can never supersede a good anchor.
    authoritative = [r for r in eligible if r['status'] in ('confirmed', 'approved_adjustment')]
    retained = []
    for row in eligible:
        newer = [r for r in authoritative if r.get('priority', 0) > row.get('priority', 0)
                 and distance(row, r) <= data['cluster_radius_inches']]
        if newer:
            winner = min(newer, key=lambda r: (-r.get('priority', 0), distance(row, r)))
            dispositions[row['session'], row['seq']] = f'superseded by {winner["session"]} / {winner["seq"]}'
        else:
            retained.append(row)
    eligible = retained
    clusters = []
    for row in sorted(eligible, key=lambda r: (r['session'], r['seq'])):
        connected = [c for c in clusters if any(distance(row, a) <= data['cluster_radius_inches'] for a in c)]
        merged = [row]
        for c in connected:
            merged.extend(c)
            clusters.remove(c)
        clusters.append(merged)
    points = []
    for cluster in clusters:
        spread = max(r['desiredAim'] for r in cluster) - min(r['desiredAim'] for r in cluster)
        diameter = max(distance(a, b) for a in cluster for b in cluster)
        if spread > data['conflict_target_spread_inches'] or diameter > data['cluster_radius_inches']:
            for row in cluster:
                dispositions[row['session'], row['seq']] = 'conflict / retest'
            continue
        confirmed = [r for r in cluster if r['status'] in ('confirmed', 'approved_adjustment')]
        for row in cluster:
            dispositions[row['session'], row['seq']] = (
                'active visual trial (unmeasured; retest)' if row.get('evidenceType') == 'visual_trial'
                else 'active approved adjustment (retest)' if row['status'] == 'approved_adjustment'
                else 'active confirmed' if row in confirmed else 'untested candidate')
        if confirmed:
            # Candidates never contribute to the average, even if they agree with good shots.
            points.append(dict(x=sum(r['x'] for r in confirmed) / len(confirmed),
                               y=sum(r['cy'] for r in confirmed) / len(confirmed),
                               target=sum(r['desiredAim'] for r in confirmed) / len(confirmed),
                               sources=confirmed))
    return sorted(points, key=lambda p: (p['x'], p['y'])), dispositions


def render(data):
    points, dispositions = prepare(data)
    revision = hashlib.sha256(json.dumps([(p['x'], p['y'], p['target']) for p in points]).encode()).hexdigest()[:12]
    lines = [f'    public static final String DATA_REVISION = "{revision}";',
             '    public static Point[] POINTS = {']
    for p in points:
        sources = ', '.join(f'{r["session"]} seq {r["seq"]}' for r in p['sources'])
        lines.append(f'            new Point({p["x"]!r}, {p["y"]!r}, {p["target"]!r}), // {sources}')
    lines.append('    };\n')
    source = JAVA.read_text()
    before, rest = source.split(START)
    _, after = rest.split(END)
    java = before + START + '\n'.join(lines) + END + after
    report = ['# Position aim calibration review', '',
              'Generated by `python3 scripts/build_position_aim_2026.py` from the versioned observation ledger.', '',
              f'{len(points)} active position anchors. For shot-derived evidence, only explicitly good or user-approved aim observations with feed-pose drift <= '
              f'{data["maximum_training_drift_inches"]:g} inches are eligible. Consistent repeats within '
              f'{data["cluster_radius_inches"]:g} inch are averaged. Nearby target spread > '
              f'{data["conflict_target_spread_inches"]:g} inch, or a chained cluster extending beyond the radius, requires retest.', '',
              'Explicitly prioritized deliberate trials supersede older evidence within the one-inch position neighborhood. '
              'This uses folded X/Y distance, never X alone. Approved adjustments are active tuning targets requiring retest, '
              'not measured successful outcomes. Unapproved candidates cannot supersede good anchors.', '',
              'Explicit picture-based visual trials are a separate unmeasured evidence type. They can be activated '
              'without a captured shooting-pose drift value, and are always marked for retest. '
              'Set enable_visual_trials=false and regenerate to restore the measured/previous approved set.', '',
              'Candidates do not become active position anchors. Older tuning values already in the fallback X map are preserved. '
              'Reverted observations and shots without explicit aim approval stay out of the position-anchor set. '
              'Targets are requested field X, not measured ball landing coordinates. Coordinates are from sequence requests; '
              'the drift screen reduces, but does not eliminate, uncertainty about release position. '
              'Y is folded as min(Y,144-Y); X is unchanged.', '',
              'TeleOp uses a local residual correction over the existing X map within 4 inches of these anchors. '
              'The correction fades to zero at the boundary; outside coverage the X map is unchanged. '
              'This deliberately avoids replacing the entire field with the broad 2D estimator that performed worse in the practice review. '
              'Autonomous keeps its original X map. Switch PositionAimTable2026.ENABLED off to restore TeleOp X-only aim.', '',
              '| Session | Note / log ID | X | Y | Requested aim X | Review | Use |',
              '| --- | ---: | ---: | ---: | ---: | --- | --- |']
    for row in data['observations']:
        report.append(f'| {row["session"]} | {row["n"]} / {row["seq"]} | {row["x"]:.4f} | {row["y"]:.4f} | '
                      f'{row["desiredAim"]:.4f} | {row["status"]} | {dispositions[row["session"], row["seq"]]} |')
    report += ['', '## Active averaged anchors', '', '| X | Folded Y | Aim X | Reviewed or approved observations |', '| ---: | ---: | ---: | --- |']
    for p in points:
        sources = ', '.join(f'{r["session"]} / {r["seq"]}' for r in p['sources'])
        report.append(f'| {p["x"]:.4f} | {p["y"]:.4f} | {p["target"]:.4f} | {sources} |')
    return java, '\n'.join(report) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Fail if generated source/audit is stale')
    args = parser.parse_args()
    java, report = render(json.loads(DATA.read_text()))
    for path, text in ((JAVA, java), (REPORT, report)):
        if args.check:
            if path.read_text() != text:
                raise SystemExit(f'Stale generated file: {path}')
        else:
            path.write_text(text)
    print('Position aim source and audit are current.' if args.check else 'Generated position aim source and audit.')


if __name__ == '__main__':
    main()
