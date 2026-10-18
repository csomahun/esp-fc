import unittest
from analyze_flow_yaw import analyze, fit, moments


class YawAnalysisTests(unittest.TestCase):
    def test_signed_fits(self):
        rows = [{"delta_yaw_rad": x, "y": 3*x+2} for x in (-.1, -.05, .04, .08)]
        r = fit(rows, "y")
        self.assertAlmostEqual(3, r["slope"])
        self.assertAlmostEqual(2, r["intercept"])
        self.assertAlmostEqual(1, r["r2"])
        self.assertAlmostEqual(1, r["correlation"])

    def test_noise_and_zero_variance(self):
        r = moments([-1, 1])
        self.assertEqual(0, r["mean"])
        self.assertEqual(1, r["rms"])
        self.assertEqual(1, r["stddev"])
        self.assertIsNone(fit([{"delta_yaw_rad": 0, "y": 0}]*3, "y")["slope"])

    def test_quality_rejection_and_coverage(self):
        base = dict(timestamp_us=1000, sequence=1, flow_dt_s=.04, flow_timing_valid=1,
                    gyro_timing_valid=1, calibration_valid=1, yaw_integration_valid=1,
                    gyro_yaw_rad_s=1, delta_yaw_rad=.04, delta_roll_rad=0, delta_pitch_rad=0,
                    attitude_roll_rad=0, attitude_pitch_rad=0, corrected_x=2, corrected_y=3,
                    diag_translational_x=2, diag_translational_y=3, diag_rotation_valid=1, rotation_comp_enabled=1)
        def line(d):
            return "FLOWROT,"+",".join(f"{k}={v}" for k,v in d.items())
        bad = dict(base, timestamp_us=2000, sequence=3, yaw_integration_valid=0)
        r = analyze(line(base)+"\n"+line(bad))
        self.assertEqual(1, r["accepted_rows"])
        self.assertEqual(1, r["rejected_rows"])
        self.assertEqual(1, r["sequence_numbers_missing"])
        self.assertEqual(1, r["rejection_reasons_nonexclusive"]["yaw_integration_valid"])
        extended = dict(base, translation_x=0, translation_y=0, yaw_compensation_valid=1)
        result = analyze(line(extended))
        self.assertIn("translation_y", result["fits"]["all_yaw"])
        self.assertEqual(1, result["accepted_rows"])
        extended["yaw_compensation_valid"] = 0
        self.assertEqual(0, analyze(line(extended))["accepted_rows"])

    def test_missing_data_is_rejected(self):
        self.assertEqual(1, analyze("FLOWROT,sequence=1")["rejected_rows"])


if __name__ == "__main__":
    unittest.main()
