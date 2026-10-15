import math
import unittest
import analyze_flow_rotation_batch as b


def capture(session='a', cid='1', axis=None, lag=0):
    rows=[]
    for i in range(160):
        t=i*.04
        a=.02*math.sin(5*t) if axis!=1 else 0
        p=.025*math.cos(7*t) if axis!=0 else 0
        x=-10000*(.02*math.sin(5*(t-lag)) if axis!=1 else 0)
        y=9000*(.025*math.cos(7*(t-lag)) if axis!=0 else 0)
        rows.append(dict(timestamp_us=10000000+i*40000,sequence=i,raw_x=x+1,raw_y=y-2,bias_x=1,bias_y=-2,corrected_x=x,corrected_y=y,delta_roll_rad=a,delta_pitch_rad=p,flow_dt_s=.04,attitude_roll_rad=0,attitude_pitch_rad=0,calibration_valid=1,flow_timing_valid=1,gyro_timing_valid=1))
    c=b.Capture(session,cid,'NORMAL',[b.RawRow(r,i) for i,r in enumerate(rows)],dict(sample_count=len(rows)))
    b.prepare(c,[dict(result='PASS',stored_bias_x=1,stored_bias_y=-2)])
    return c


class BatchTests(unittest.TestCase):
    def test_parse_dedup_bias(self):
        c=capture(); rows='\n'.join('FLOWROT,'+','.join(f'{k}={v}' for k,v in r.values.items()) for r in c.raw)
        text='FLOW_BIAS_VALIDATE result=PASS\nstored_bias_x=1 stored_bias_y=-2\n'+rows+'\nFLOWROT FIT sample_count=160 capture_id=1\nFLOWROT FIT sample_count=160 capture_id=1\n'+rows+'\nFLOWROT FIT sample_count=160 capture_id=1'
        s=b.parse_text(text,'test');self.assertEqual(len(s.captures),1);self.assertEqual(s.summary_only,1);self.assertEqual(s.duplicates,1)
        self.assertEqual(s.captures[0].correction_errors,0)
        self.assertAlmostEqual(s.captures[0].rows[0]['corrected_y'],225)

    def test_gates_and_reconstruction(self):
        c=capture();c.raw[0].values['calibration_valid']=0;c.raw[1].values['corrected_x']=999
        c.rows=[];b.prepare(c,[dict(result='PASS',stored_bias_x=1,stored_bias_y=-2)])
        self.assertEqual(len(c.rows),159);self.assertGreater(c.correction_errors,0)
        self.assertAlmostEqual(c.rows[0]['corrected_x'],c.raw[1].values['raw_x']-1)

    def test_stationary(self):
        c=capture()
        for r in c.raw:r.values['delta_roll_rad']=r.values['delta_pitch_rad']=0
        c.rows=[];b.prepare(c,[dict(result='PASS',stored_bias_x=1,stored_bias_y=-2)])
        self.assertTrue(c.stationary);self.assertEqual(b.estimate([c])[0],[None]*4)

    def test_segmented_partial(self):
        c=capture(axis=0);c.mode='SEGMENTED';c.meta.update(status='INCOMPLETE',quality='pitch_settle_failed')
        for i,r in enumerate(c.raw):
            r.values.update(elapsed_us=1040000+i*40000,interval_start_us=r.values['timestamp_us']-40000,phase='ROLL_FIT')
        c.rows=[];b.prepare(c,[dict(result='PASS',stored_bias_x=1,stored_bias_y=-2)])
        self.assertFalse(c.complete);self.assertGreater(len(c.subset(0).rows),10);self.assertEqual(len(c.subset(1).rows),0)

    def test_independent_columns(self):
        cs=[capture(axis=0),capture('b',axis=1)]
        for c in cs:
            for row in c.rows:
                row['corrected_x']+=321*row['delta_pitch_rad']
                row['corrected_y']-=456*row['delta_roll_rad']
        k,_=b.estimate(cs)
        for x,y in zip(k,[-10000,321,-456,9000]):self.assertAlmostEqual(x,y)

    def test_invalid_rows_and_context(self):
        for key,value in [('flow_timing_valid',0),('gyro_timing_valid',0),('attitude_roll_rad',1),('delta_roll_rad',float('nan')),('flow_dt_s',.2)]:
            c=capture();c.raw[0].values[key]=value
            b.prepare(c,[dict(result='PASS',stored_bias_x=1,stored_bias_y=-2)])
            self.assertEqual(len(c.rows),159)
        c=capture();b.prepare(c,[]);self.assertFalse(c.context_ok);self.assertEqual(len(c.rows),0)

    def test_missing_pitch_is_not_fabricated(self):
        cs=[capture('a',axis=0),capture('b',axis=0)]
        self.assertIsNone(b.estimate(cs)[0][1]);self.assertEqual(b.bootstrap(cs,20)['unidentified_draws'],20)

    def test_cv_excludes_capture_and_session(self):
        cs=[capture('a','1',0),capture('a','2',1),capture('b','3',0),capture('b','4',1)]
        self.assertEqual(len(b.cv(cs)),4)
        for f in b.cv(cs,True):
            self.assertEqual(len(f['results']),2)
            self.assertTrue(all(r['session']==f['held'] for r in f['results']))
            self.assertAlmostEqual(f['k'][0],-10000)

    def test_bootstrap_capture_determinism(self):
        cs=[capture('a','1',0),capture('a','2',1),capture('b','3',0),capture('b','4',1)]
        self.assertEqual(b.bootstrap(cs,50),b.bootstrap(cs,50))
        self.assertAlmostEqual(b.bootstrap(cs,50)['intervals'][0][0],-10000)
        self.assertEqual(b.estimate(cs),b.estimate(cs))

    def test_huber(self):
        c=capture(axis=0);c.rows[20]['corrected_x']+=20000
        self.assertLess(abs(b.slope(c.rows,0,0,True)+10000),abs(b.slope(c.rows,0,0)+10000))

    def test_latency(self):
        result=b.latency([capture(lag=.04)])
        self.assertEqual(result['best']['lag_ms'],40)
        self.assertGreater(result['best']['score'],result['zero']['score'])


if __name__=='__main__':unittest.main()

