import dataclasses
import unittest
import analyze_flow_timing as t
from test_analyze_flow_rotation_batch import capture

class TimingTests(unittest.TestCase):
    def test_exact_irregular_boundaries(self):
        rows=[dict(timestamp_us=10000,flow_dt_s=.01,delta_roll_rad=.01,delta_pitch_rad=.02),dict(timestamp_us=27000,flow_dt_s=.017,delta_roll_rad=.034,delta_pitch_rad=.051)]
        v=t.integrate(rows,5000,20000)
        self.assertAlmostEqual(v[0],.025);self.assertAlmostEqual(v[1],.04)
        self.assertIsNone(t.integrate(rows,-3,20000));self.assertIsNone(t.integrate(rows,0,30000))
        rows[1]['flow_dt_s']=.01;self.assertIsNone(t.integrate(rows,0,27000))

    def test_discrete_and_midpoint(self):
        c=capture();a=t.shifted(c,'current');p=t.shifted(c,'previous_interval');n=t.shifted(c,'advanced_interval')
        self.assertEqual(a,t.shifted(c,'midpoint_label_only'))
        self.assertNotIn(0,p);self.assertNotIn(len(c.rows)-1,n)
        self.assertAlmostEqual(p[10]['delta_roll_rad'],c.rows[9]['delta_roll_rad'])
        self.assertAlmostEqual(n[10]['delta_roll_rad'],c.rows[11]['delta_roll_rad'])

    def test_models_recover_and_robust(self):
        c=capture();k=t.fit_model([c],'full')
        for x,y in zip(k,[-10000,0,0,9000]):self.assertAlmostEqual(x,y)
        self.assertEqual(t.fit_model([c],'diagonal')[1:3],[0,0])
        c.rows[20]['corrected_x']+=20000
        self.assertLess(abs(t.fit_model([c],'huber')[0]+10000),abs(t.fit_model([c],'full')[0]+10000))

    def test_nested_known_lag_and_outer_isolation(self):
        cs=[]
        for name in ('a','b','c'):
            for i in ('1','2'):
                c=capture(name,i)
                original=[dict(r) for r in c.rows]
                for j,r in enumerate(c.rows):
                    if j:r['corrected_x']=original[j-1]['corrected_x'];r['corrected_y']=original[j-1]['corrected_y']
                cs.append(c)
        cache,support=t.prepare(cs);old=t.LAGS;t.LAGS=(0,40)
        try:
            result=t.nested(cache)
            self.assertTrue(all(v['selected_lag_ms']==40 for v in result))
            # Changing only the held session cannot change its inner sweep or selected lag.
            altered={h:[dataclasses.replace(c,rows=[dict(r,corrected_x=r['corrected_x']*3) for r in c.rows]) if c.session=='a' else c for c in vals] for h,vals in cache.items()}
            changed=t.nested(altered)
            self.assertEqual([v['inner'] for v in result if v['held']=='a'],[v['inner'] for v in changed if v['held']=='a'])
        finally:t.LAGS=old

if __name__=='__main__':unittest.main()
