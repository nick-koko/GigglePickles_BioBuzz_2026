from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from export_pp_2026 import PEDRO_DIR, SHOT_CONTROLLER, strip_comments, parse_constants, load_opmode, expand, build_pp, robot_settings


class ThreeTipAloneExportTest(unittest.TestCase):
    def test_all_modes_routes_and_shot_counts(self):
        constants = parse_constants(strip_comments(SHOT_CONTROLLER.read_text(encoding="utf-8")))
        source = load_opmode(PEDRO_DIR / "CloseShootingAloneWithTurret.java", constants)
        variants = expand(source.commands["autonomousSequence"][1], source)
        self.assertEqual(len(variants), 16)
        for v in variants:
            three = v.decisions["threeTipAlone"]
            far = v.decisions["shootLastBallsFromFar"]
            vision = v.decisions["useLimelight"]
            expected = ["gardenPath"]
            if v.decisions["getBallCount"]:
                expected += ["gardenBackupPath", "gardenReturnPath"]
            expected += ["gardenToFarPath", "flowerFarPath"]
            if three:
                expected += ["partnerPickupPath", "partnerCloseReturnPath"]
                if far:
                    expected += ["closeToFarPath", "parkingFromFarPath"]
                else:
                    expected += ["threeTipFlowerNearPath", "threeTipCloseReturnPath", "threeTipParkingPath"]
            else:
                expected += ["farReturnPath", "flowerNearPath"]
                if vision:
                    expected += ["closeReturnPath"]
                    if far:
                        expected += ["closeToFarPath"]
                else:
                    expected += ["lastFarReturnPath" if far else "closeReturnPath"]
                expected += ["parkingFromFarPath" if far else "parkingPath"]
            self.assertEqual([e.value for e in v.events if e.kind == "path"], expected)
            self.assertEqual([e.value for e in v.events if e.kind == "shoot"], [.5] * (5 if three and not far else 4))
            pp = build_pp(source, v, robot_settings(), source.constants["FEED_SECONDS"])
            self.assertEqual(pp["startPoint"]["headingDeg"], 270)
            self.assertEqual(pp["lines"][-1]["endPoint"], {"x": 13., "y": 95.3931})
            for previous, following in zip(pp["lines"], pp["lines"][1:]):
                next_start = source.poses[source.paths[following["name"]].points[0]]
                self.assertAlmostEqual(previous["endPoint"]["x"], next_start[0], delta=.005)
                self.assertAlmostEqual(previous["endPoint"]["y"], next_start[1], delta=.005)

    def test_pasted_three_tip_points_and_headings(self):
        source = load_opmode(PEDRO_DIR / "CloseShootingAloneWithTurret.java", {})
        expected = {
            "threeTipFlowerNearFromClose": [(42.92, 14.34), (48.1286, 20.3037), (36.8512, 49.0427), (13., 45.633)],
            "threeTipCloseShootingFromFlower": [(13., 45.633), (36.8512, 30.), (42.92, 14.34)],
            "farPartnerPickup": [(46.22, 128.8), (36.9429, 105.9457), (34.7579, 135.92), (17.9992, 131.6677)],
            "closeShootingFromPartnerPickup": [(17.9992, 131.6677), (45.3478, 133.6692), (17.2035, 44.4339), (42.92, 14.34)],
            "threeTipParking": [(42.92, 14.34), (8.1788, 74.5683), (13., 95.3931)],
        }
        for name, points in expected.items():
            self.assertEqual([source.poses[p][:2] for p in source.paths[name].points], points, name)
        for name, times in [("farPartnerPickup", [.1602, .3882, .5836, 1]),
                            ("closeShootingFromPartnerPickup", [.1901, .5202, .7835, 1])]:
            self.assertEqual([t for t, heading in source.paths[name].heading["segments"]], times)


if __name__ == "__main__":
    unittest.main()
