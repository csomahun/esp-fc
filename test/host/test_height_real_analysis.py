import importlib.util, pathlib, unittest
ROOT=pathlib.Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('analysis',ROOT/'tools/analyze_height_fixture.py');a=importlib.util.module_from_spec(spec);spec.loader.exec_module(a)
class RealCapture(unittest.TestCase):
 def setUp(self):self.rows,self.report=a.analyze(ROOT/'test/data/height_20_50_20_real.txt')
 def test_fixture_identity_and_completeness(self):
  self.assertEqual(self.report['fixture_sha256'],'a24b08ff0ff2e209d60a7c159d5e523985dc26a554b66d78383fefda95be20f0');self.assertEqual(len(self.rows),100);self.assertAlmostEqual(self.report['duration_s'],9.899997)
 def test_recorded_metrics(self):
  r=self.report['results']['recorded_raw'];self.assertAlmostEqual(r['peak_m'],.9067582);self.assertAlmostEqual(r['low_to_high_m'],.420911996,places=7);self.assertAlmostEqual(r['return_error_m'],.03185715,places=7)
 def test_filter_metrics_and_signal_delays(self):
  r=self.report['results']['median_plus_pt1'];self.assertAlmostEqual(r['peak_m'],.8739256599656);self.assertAlmostEqual(r['low_to_high_m'],.392662247,places=7);self.assertAlmostEqual(r['return_error_m'],-.034022695,places=7)
  d=self.report['common_midpoint_filter_delay_s']['median_plus_pt1'];self.assertAlmostEqual(d['rise'],.508777383,places=7);self.assertAlmostEqual(d['fall'],.882848581,places=7)
 def test_no_invented_camera_offset(self):self.assertIsNone(self.report['camera_min_m'])
 def test_constant_sequence_and_single_spike(self):
  rows=[{'t':i*.1,'height_m':.5 if i!=10 else 4} for i in range(30)];a.smooth(rows);self.assertTrue(all(r['flow_m_replay']==.5 for r in rows))
if __name__=='__main__':unittest.main()
