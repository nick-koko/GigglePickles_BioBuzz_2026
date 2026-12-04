import sys
from pathlib import Path
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from shot_timing_2026 import shot_timing


class ShotTimingTest(unittest.TestCase):
    def test_gate_delay_does_not_move_actual_feed_back_to_request(self):
        rows=[dict(sequence_start_t_ms='1000',match_t_ms='1040',feeding='false',sequence_elapsed_s='0'),
              dict(sequence_start_t_ms='1000',match_t_ms='1180',feeding='true',sequence_elapsed_s='.04'),
              dict(sequence_start_t_ms='1000',match_t_ms='1220',feeding='true',sequence_elapsed_s='.08')]
        timing=shot_timing(rows)
        self.assertEqual(timing['feed_ms'],1140)
        self.assertEqual(timing['basis'],'FEED_ELAPSED_CLOCK')
        self.assertAlmostEqual(timing['request_to_feed_s'],.14)

    def test_explicit_feed_overrides_rounded_elapsed_and_stale_timestamp(self):
        rows=[dict(sequence_start_t_ms='1000',match_t_ms='1145',feeding='true',sequence_elapsed_s='.004',
                   sequence_feed_start_t_ms='1141.2',sequence_gate_open_command_t_ms='1002'),
              dict(sequence_start_t_ms='1000',match_t_ms='1180',feeding='true',sequence_elapsed_s='.04',
                   sequence_feed_start_t_ms='400',sequence_gate_open_command_t_ms='400')]
        timing=shot_timing(rows)
        self.assertEqual(timing['feed_ms'],1141.2)
        self.assertEqual(timing['gate_command_ms'],1002)
        self.assertEqual(timing['basis'],'EXPLICIT_FEED_TIMESTAMP')

    def test_canceled_gate_preparation_is_not_a_shot(self):
        timing=shot_timing([dict(sequence_start_t_ms='1000',match_t_ms='1040',feeding='false',
                                sequence_feed_start_t_ms='500',sequence_elapsed_s='0')])
        self.assertIsNone(timing['feed_ms'])
        self.assertEqual(timing['basis'],'NO_FEED_OBSERVED')

    def test_old_files_fall_back_with_explicit_legacy_label(self):
        timing=shot_timing([dict(sequence_start_t_ms='1000',match_t_ms='1040')])
        self.assertEqual(timing['feed_ms'],1000)
        self.assertEqual(timing['basis'],'LEGACY_REQUEST_TIMESTAMP')


if __name__=='__main__':unittest.main()
