"""Standard-library tests; optionally also validate using RobotPy's official DataLogReader."""
import csv
import importlib.util
import io
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import convert_logs_2026 as converter


def read_records(path):
    """Independent reader uses variable widths (unlike the converter's fixed-width writer)."""
    data = io.BytesIO(path.read_bytes())
    assert data.read(6) == b"WPILOG"
    version, extra_size = struct.unpack("<HI", data.read(6))
    assert version == 0x0100
    data.read(extra_size)
    entries, result = {}, []
    while header := data.read(1):
        flags = header[0]
        entry = int.from_bytes(data.read((flags & 3) + 1), "little")
        size = int.from_bytes(data.read(((flags >> 2) & 3) + 1), "little")
        timestamp = int.from_bytes(data.read(((flags >> 4) & 7) + 1), "little")
        payload = data.read(size)
        assert len(payload) == size
        if entry == 0:
            assert payload[0] == 0
            control = io.BytesIO(payload[1:])
            entry_id = struct.unpack("<I", control.read(4))[0]
            strings = []
            for _ in range(3):
                length = struct.unpack("<I", control.read(4))[0]
                strings.append(control.read(length).decode())
            entries[entry_id] = strings[:2]
        else:
            name, kind = entries[entry]
            result.append((name, kind, timestamp, payload))
    return result


class ConvertTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.output = self.root / "run.wpilog"

    def tearDown(self):
        self.directory.cleanup()

    def csv(self, name="match.csv", session="one", epoch=100000, detail=False):
        fields = ["schema_version", "session_id", "phase", "match_t_ms", "epoch_ms", "event", "note",
                  "robot_x_in", "robot_y_in", "robot_heading_deg", "turret_robot_relative_deg",
                  "sequence_id", "target_x_in", "target_y_in", "ball_count"]
        if detail:
            fields.append("controller_power_before_boost")
        path = self.root / name
        with path.open("w",newline="",encoding="utf-8") as stream:
            writer = csv.DictWriter(stream,fields)
            writer.writeheader()
            for time, event, sequence in ((0,"SESSION_START",0),(20,"SHOT_START",1),(40,"SESSION_END",1)):
                row = dict(zip(fields,[1,session,"AUTO",time,epoch+time,event,'note, "quoted"\nline',
                                       72,72,0,180,sequence,58,60,4]))
                if detail:
                    row["controller_power_before_boost"] = .48
                writer.writerow(row)
        return path

    def test_modern_geometry_and_units(self):
        path = self.csv()
        self.assertEqual(converter.convert([path],self.output),3)
        records = read_records(self.output)
        self.assertTrue(any(r[:2]==("/.schema/struct:Pose2d","structschema") for r in records))
        pose = next(r for r in records if r[0]=="/Replay/RobotPose")
        self.assertEqual(pose[1],"struct:Pose2d")
        x,y,h = struct.unpack("<ddd",pose[3])
        self.assertAlmostEqual(x,0); self.assertAlmostEqual(y,0); self.assertAlmostEqual(h,converter.math.pi/2)
        shots = [r for r in records if r[0]=="/Replay/CommandedVolleyLocations"]
        self.assertEqual(len(shots),1)
        self.assertEqual(shots[0][2],20000)
        self.assertEqual(len(shots[0][3]),24)
        self.assertTrue(any(r[0]=="/Match/note" and b'"quoted"\n' in r[3] for r in records))
        if importlib.util.find_spec("wpiutil"):
            from wpiutil.log import DataLogReader
            reader = DataLogReader(str(self.output))
            self.assertTrue(reader.isValid())
            official = list(reader)
            self.assertTrue(len(official)>len(records))

    def test_detail_merge_and_types(self):
        match, detail = self.csv(), self.csv("shot_detail.csv",detail=True)
        self.assertEqual(converter.convert([match,detail],self.output),6)
        records = read_records(self.output)
        self.assertTrue(any(r[0]=="/ShotDetail/controller_power_before_boost" for r in records))
        self.assertEqual(len([r for r in records if r[0]=="/Replay/CommandedVolleyLocations"]),1)

    def test_extended_shooter_profile_columns_remain_schema_one_compatible(self):
        path=self.csv()
        with path.open(newline="",encoding="utf-8") as stream:
            reader=csv.DictReader(stream)
            fields=reader.fieldnames+["shooter_power_profile","shooter_startup_exit_reason"]
            rows=list(reader)
        for row in rows:
            row.update(shooter_power_profile="RUNNING",shooter_startup_exit_reason="PROFILE_DISABLED")
        with path.open("w",newline="",encoding="utf-8") as stream:
            writer=csv.DictWriter(stream,fields);writer.writeheader();writer.writerows(rows)
        converter.convert([path],self.output)
        records=read_records(self.output)
        self.assertTrue(any(r[0]=="/Match/shooter_power_profile" and r[1]=="string" and r[3]==b"RUNNING" for r in records))
        self.assertTrue(any(r[0]=="/Match/shooter_startup_exit_reason" and r[3]==b"PROFILE_DISABLED" for r in records))

    def test_cross_run_requires_wall_timeline(self):
        a,b=self.csv(),self.csv("teleop.csv",session="two",epoch=110000)
        with self.assertRaises(ValueError): converter.convert([a,b],self.output)
        converter.convert([a,b],self.output,timeline="wall")
        records=read_records(self.output)
        self.assertEqual(len([r for r in records if r[0]=="/Replay/CommandedVolleyLocations"]),2)
        self.assertTrue(any(r[2]==10000000 for r in records))

    def test_gate_counting_and_moving_compensation_columns_roundtrip(self):
        path=self.csv()
        with path.open(newline="",encoding="utf-8") as stream:
            reader=csv.DictReader(stream);fields=reader.fieldnames;rows=list(reader)
        extras={"build_id":"2d57bd5a-source1234","sequence_phase":"GATE_PREPARATION",
                "sequence_feed_start_t_ms":"NaN","sequence_gate_open_command_t_ms":10,
                "middle_high_edge_armed":"false","middle_high_clear_s":.033,
                "upper_beams_overlap_s":.21,"ball_count_recovery_reason":"UPPER_OVERLAP_TIMER",
                "rpm_before_moving_compensation":3000,"moving_rpm_compensation":80,
                "rpm_after_moving_compensation":3080,
                "turret_left_command":.4,"turret_right_command":.41,"turret_raw_quad_ticks":123,
                "turret_raw_analog_phase_deg":180,"turret_raw_analog_voltage":1.6,
                "turret_feedback_trim_deg":1.3,"turret_trim_limited":"true",
                "turret_encoder_disagreement_deg":.2,"turret_integral_trim_deg":.5,
                "shot_rpm_ready":"true","shooter_recovery_assist_power":.075,
                "shot_rpm_gate_reason":"PREPARATION_RETAINED","shot_permission_reason":"READY",
                "turret_integral_state":"PAUSED_CHASSIS_MOTION","turret_integral_reset_reason":"TARGET_JUMP",
                "turret_integral_reset_count":2,"turret_calibration_summary":"source=STARTUP_CENTER resolved_center_deg=2",
                "turret_encoder_signed_disagreement_deg":-2.1,"shooter_power_request":.9,
                "shooter_slew_limited":"true","shooter_active_slew_up_per_s":6,
                "shot_rpm_held":"true","held_shot_rpm":3150,"shooter_feeding_load_support_power":.06,
                "automatic_map_rpm":2999,"automatic_map_target_x_in":53.5,"shot_tuning_mode":"true",
                "selected_intake_power":.4,"selected_transfer_power":.4,"selected_feeder_power":.28,
                "applied_intake_power":.4,"applied_transfer_power":.4,"applied_feeder_power":.28,
                "intake_control_mode":"POWER"}
        fields+=list(extras)
        for row in rows:row.update(extras)
        with path.open("w",newline="",encoding="utf-8") as stream:
            writer=csv.DictWriter(stream,fields);writer.writeheader();writer.writerows(rows)
        converter.convert([path],self.output)
        records=read_records(self.output)
        self.assertTrue(any(r[0]=="/Match/build_id" and r[3]==b"2d57bd5a-source1234" for r in records))
        self.assertTrue(any(r[0]=="/Match/middle_high_edge_armed" and r[1]=="boolean" and r[3]==b"\0" for r in records))
        self.assertTrue(any(r[0]=="/Match/moving_rpm_compensation" and struct.unpack("<d",r[3])[0]==80 for r in records))
        self.assertTrue(any(r[0]=="/Match/turret_raw_quad_ticks" and struct.unpack("<d",r[3])[0]==123 for r in records))
        self.assertTrue(any(r[0]=="/Match/turret_trim_limited" and r[1]=="boolean" and r[3]==b"\1" for r in records))
        self.assertTrue(any(r[0]=="/Match/shot_rpm_ready" and r[1]=="boolean" and r[3]==b"\1" for r in records))
        self.assertTrue(any(r[0]=="/Match/shooter_recovery_assist_power" and struct.unpack("<d",r[3])[0]==.075 for r in records))
        self.assertTrue(any(r[0]=="/Match/shot_rpm_gate_reason" and r[1]=="string" and r[3]==b"PREPARATION_RETAINED" for r in records))
        self.assertTrue(any(r[0]=="/Match/turret_calibration_summary" and r[1]=="string" for r in records))
        self.assertTrue(any(r[0]=="/Match/shooter_slew_limited" and r[1]=="boolean" for r in records))
        self.assertTrue(any(r[0]=="/Match/automatic_map_rpm" and struct.unpack("<d",r[3])[0]==2999 for r in records))
        self.assertTrue(any(r[0]=="/Match/shot_tuning_mode" and r[1]=="boolean" and r[3]==b"\1" for r in records))
        self.assertTrue(any(r[0]=="/Match/applied_feeder_power" and struct.unpack("<d",r[3])[0]==.28 for r in records))
        self.assertTrue(any(r[0]=="/Match/intake_control_mode" and r[1]=="string" and r[3]==b"POWER" for r in records))
        self.assertTrue(any(r[0]=="/Match/held_shot_rpm" and struct.unpack("<d",r[3])[0]==3150 for r in records))
        self.assertTrue(any(r[0]=="/Match/turret_encoder_signed_disagreement_deg" and struct.unpack("<d",r[3])[0]==-2.1 for r in records))

    def test_experiment_metadata_and_feed_power_roundtrip(self):
        path=self.csv("shot_detail.csv",detail=True)
        with path.open(newline="",encoding="utf-8") as stream:
            reader=csv.DictReader(stream);fields=reader.fieldnames;rows=list(reader)
        extras={"test_suite":"COMPARE_FEED_POWER","test_run_label":"four weights, camera A",
                "test_battery_condition":"LOW","test_trial_id":2,"test_attempt_id":3,
                "test_profile":"TRANSFER_MILD","test_condition":"STEP_DOWN","test_phase":"FEEDING",
                "test_abort_reason":"","test_final_target_rpm":3196,"test_initial_target_rpm":3396,
                "test_confirmed_load":4,"test_feed_enabled":"false","shoot_intake_setting_power":.5,"shoot_transfer_setting_power":.425}
        fields+=list(extras)
        for row in rows:row.update(extras)
        with path.open("w",newline="",encoding="utf-8") as stream:
            writer=csv.DictWriter(stream,fields);writer.writeheader();writer.writerows(rows)
        converter.convert([path],self.output);records=read_records(self.output)
        self.assertTrue(any(r[0]=="/ShotDetail/test_profile" and r[1]=="string" and r[3]==b"TRANSFER_MILD" for r in records))
        self.assertTrue(any(r[0]=="/ShotDetail/test_condition" and r[3]==b"STEP_DOWN" for r in records))
        self.assertTrue(any(r[0]=="/ShotDetail/test_feed_enabled" and r[1]=="boolean" and r[3]==b"\x00" for r in records))
        self.assertTrue(any(r[0]=="/ShotDetail/shoot_transfer_setting_power" and struct.unpack("<d",r[3])[0]==.425 for r in records))

    def test_detail_only_replay_and_raw_pedro_frame(self):
        path=self.csv("shot_detail.csv",detail=True)
        converter.convert([path],self.output,frame="pedro")
        pose=next(r for r in read_records(self.output) if r[0]=="/Replay/RobotPose")
        self.assertEqual(struct.unpack("<ddd",pose[3]),(72*.0254,72*.0254,0))

    def test_incomplete_tail_recovery(self):
        path=self.csv()
        with path.open("a") as stream: stream.write("1,one,AUTO,100")
        self.assertEqual(converter.convert([path],self.output),3)

    def test_no_time_reordering(self):
        path=self.csv()
        with path.open("a",newline="") as stream:
            stream.write('1,one,AUTO,5,100005,SAMPLE,note,72,72,0,180,1,58,60,4\n')
        with self.assertRaises(ValueError): converter.convert([path],self.output)


if __name__=="__main__": unittest.main()
