from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from export_pp_2026 import PEDRO_DIR, SHOT_CONTROLLER, strip_comments, parse_constants, load_opmode, expand, build_pp, robot_settings


class PartnerOnceExportTest(unittest.TestCase):
    def test_both_hive_routes_and_retry_variants(self):
        constants = parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding="utf-8")))
        source = load_opmode(PEDRO_DIR / "CloseWithPartnerShootingOnlyOnceWithTurret.java", constants)
        variants = expand(source.commands["autonomousSequence"][1], source)
        self.assertEqual(len(variants), 6)
        for v in variants:
            paths = [e.value for e in v.events if e.kind == "path"]
            if v.decisions["weAreShootOncePartner"]:
                self.assertEqual(paths, ["farPartnerParkingPath"])
                self.assertEqual(sum(e.kind == "shoot" for e in v.events), 1)
                self.assertIn("waitUntil20ToPark", v.decisions)
                pp = build_pp(source, v, robot_settings(), source.constants["FEED_SECONDS"])
                self.assertEqual((pp["startPoint"]["x"], pp["startPoint"]["y"], pp["startPoint"]["headingDeg"]), (62.5, 132., 90.))
                self.assertEqual(pp["lines"][-1]["endPoint"], {"x": 13., "y": 119.})
                continue
            expected = ["gardenPath"]
            if v.decisions["getBallCount"]:
                expected += ["gardenBackupPath", "gardenReturnPath"]
            expected += ["gardenToFarPath", "flowerFarPath", "firstCloseReturnPath"]
            if v.decisions["thirdTipHiveReady"]:
                expected += ["flowerNearPath", "closeReturnPath", "parkingPath"]
                shots = 4
            else:
                expected += ["closeToFarPath", "parkingFromFarPath"]
                shots = 3
                self.assertNotIn("flowerNearPath", paths)
                self.assertNotIn("closeReturnPath", paths)
            self.assertEqual(paths, expected)
            self.assertEqual(sum(e.kind == "shoot" for e in v.events), shots)
            self.assertEqual([e.value for e in v.events if e.kind == "shoot"], [.5] * shots)
            pp = build_pp(source, v, robot_settings(), source.constants["FEED_SECONDS"])
            self.assertEqual((pp["startPoint"]["x"], pp["startPoint"]["y"], pp["startPoint"]["headingDeg"]), (54.178, 8.75, 270.))
            self.assertEqual(pp["lines"][-1]["endPoint"], {"x": 13., "y": 95.3931})

    def test_every_pasted_curve_control_and_endpoint(self):
        source = load_opmode(PEDRO_DIR / "CloseWithPartnerShootingOnlyOnceWithTurret.java", {})
        expected = {
            "gardenintakeFromClose": [(54.178, 8.75), (31.5941, 24.4275), (9.9048, 21.8446), (7.5, 6.33)],
            "gardenToFarShooting": [(7.5, 6.33), (35., 20.), (35., 85.), (35., 120.)],
            "flowerFar": [(35., 120.), (46.8042, 101.17), (46.22, 128.8)],
            "closeShootingFromFlower": [(46.22, 128.8), (29.9379, 114.8049), (24.3979, 38.0289), (42.92, 14.34)],
            "flowerNearFromClose": [(42.92, 14.34), (48.13, 20.3), (36.85, 49.0427), (13., 45.63)],
            "closeShootingFromFlower_2": [(13., 45.63), (36.8512, 30.), (42.924, 14.3419)],
            "parking": [(42.924, 14.3419), (8.1788, 74.5683), (13., 95.3931)],
        }
        for name, points in expected.items():
            self.assertEqual([source.poses[p][:2] for p in source.paths[name].points], points, name)


if __name__ == "__main__":
    unittest.main()
