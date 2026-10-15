import unittest
from analyze_flow_scale_audit import summary,fit
class ScaleAuditTests(unittest.TestCase):
 def test_robust_summary(self):
  x=summary([-1000]+list(range(1,19))+[1000],10)
  self.assertEqual(x['trim_each_tail'],2);self.assertEqual(x['median'],9.5);self.assertAlmostEqual(x['trimmed_mean'],9.5)
 def test_known_matrix(self):
  k=[-1000,20,-30,800];trials=[]
  for a,b in [(0.01,0),(0,.02),(-.03,.001)]:
   trials.append({'rows':[{'delta_roll':a,'delta_pitch':b,'corrected_x':k[0]*a+k[1]*b,'corrected_y':k[2]*a+k[3]*b}]})
  for actual,expected in zip(fit(trials),k):self.assertAlmostEqual(actual,expected)
 def test_singular_rejected(self):
  with self.assertRaises(ValueError):fit([{'rows':[dict(delta_roll=.01,delta_pitch=0,corrected_x=1,corrected_y=1)]}])
if __name__=='__main__':unittest.main()
