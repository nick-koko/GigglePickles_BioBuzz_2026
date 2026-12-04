"""Shared offline timing interpretation for old and current 2026 logs."""
import math
from statistics import median


def finite(row, key):
    try:
        value = float(row.get(key, ''))
        return value if math.isfinite(value) else None
    except (ValueError, TypeError):
        return None


def shot_timing(rows):
    """Prefer actual feed timestamp, then infer from the feed-phase elapsed clock.

    Request time is the last resort for historical logs. A cancelled gate-only
    sequence is not a feed, and a retained timestamp from an old sequence is ignored.
    """
    rows = list(rows)
    request = next((finite(r, 'sequence_start_t_ms') for r in rows
                    if finite(r, 'sequence_start_t_ms') is not None), None)
    feeding = [r for r in rows if r.get('feeding') == 'true']
    def timestamp(row,key):
        value=finite(row,key)
        observed=finite(row,'match_t_ms')
        return value if value is not None and (request is None or value>=request) and (observed is None or value<=observed+1) else None
    gate = next((timestamp(r, 'sequence_gate_open_command_t_ms') for r in rows
                 if timestamp(r, 'sequence_gate_open_command_t_ms') is not None), None)
    feed, basis = None, 'NO_FEED_OBSERVED'
    if feeding:
        direct = [timestamp(r, 'sequence_feed_start_t_ms') for r in feeding]
        direct = [x for x in direct if x is not None]
        inferred = [finite(r, 'match_t_ms') - 1000 * finite(r, 'sequence_elapsed_s')
                    for r in feeding if finite(r, 'match_t_ms') is not None
                    and finite(r, 'sequence_elapsed_s') is not None]
        inferred = [x for x in inferred if request is None or x>=request-1]
        if direct:
            feed, basis = median(direct), 'EXPLICIT_FEED_TIMESTAMP'
        elif inferred:
            feed, basis = median(inferred), 'FEED_ELAPSED_CLOCK'
        elif request is not None:
            feed, basis = request, 'LEGACY_REQUEST_TIMESTAMP'
    elif rows and not any('feeding' in r for r in rows):
        feed, basis = request, 'LEGACY_REQUEST_TIMESTAMP'
    return dict(request_ms=request, gate_command_ms=gate, feed_ms=feed, basis=basis,
                request_to_feed_s=None if feed is None or request is None else (feed-request)/1000)


def feed_start_ms(rows):
    return shot_timing(rows)['feed_ms']
