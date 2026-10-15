import math
from unittest.mock import patch
import unittest
from pathlib import Path
import analyze_flow_rotation as a

def capture(i, k=(1000,100,-80,800), noise=0):
    rows=[]
    for n in range(100):
        r=.01*math.sin(n*.23);p=.012*math.cos(n*.37)
        rows.append(dict(timestamp_us=i*11000000+n*40000,flow_dt_s=.04,delta_roll_rad=r,delta_pitch_rad=p,corrected_x=k[0]*r+k[1]*p+noise*math.sin(n*2),corrected_y=k[2]*r+k[3]*p+noise*math.cos(n*2),attitude_roll_rad=0,attitude_pitch_rad=0,calibration_valid=1,flow_timing_valid=1,gyro_timing_valid=1,bias_x=1,bias_y=2))
    return dict(meta=dict(capture_id=i*11000000,revision=1,bias_epoch=1,bias_x=1,bias_y=2),rows=rows,fit=a.fit(rows),source='synthetic')

class Tests(unittest.TestCase):
    def test_fit(self):
        f=capture(1)['fit'];self.assertTrue(f['eligible'])
        for actual,expected in zip(f['k'],(1000,100,-80,800)): self.assertAlmostEqual(actual,expected)
    def test_consensus_holdout(self):
        cs=[capture(i) for i in range(1,6)];r=a.consensus(cs)
        self.assertTrue(r['valid']);self.assertTrue(a.validate(cs,r,capture(6))['eligible'])
        self.assertFalse(a.validate(cs,r,cs[-1])['eligible'])
        self.assertFalse(a.validate(cs,r,capture(6,noise=30))['eligible'])
    def test_outlier(self):
        cs=[capture(i) for i in range(1,5)]+[capture(5,(5000,100,-80,800))]
        r=a.consensus(cs);self.assertTrue(r['valid']);self.assertEqual(r['outliers'],1)
    def test_sign_and_dominance(self):
        for k in [(-1000,100,-80,800),(100,1000,-80,800)]:
            self.assertFalse(a.consensus([capture(i) for i in range(1,5)]+[capture(5,k)])['valid'])
    def test_context_and_duplicates(self):
        cs=[capture(i) for i in range(1,6)];cs[-1]['meta']['bias_epoch']=2
        self.assertFalse(a.consensus(cs)['valid'])
        self.assertFalse(a.consensus([capture(1)]*5)['valid'])
    def test_gates(self):
        c=capture(1,noise=30);self.assertFalse(c['fit']['eligible'])
        c=capture(1);c['rows'][0]['attitude_roll_rad']=math.nan
        self.assertFalse(a.usable(c['rows'][0]))
        for v in c['rows']:v['delta_pitch_rad']=v['delta_roll_rad']
        self.assertFalse(a.fit(c['rows'])['eligible'])
    def test_parser(self):
        c=capture(1)
        lines=['FLOWROT,'+','.join(f'{k}={v}' for k,v in row.items()) for row in c['rows']]
        summary='FLOWROT FIT '+ ' '.join(f'{k}={v}' for k,v in c['meta'].items())+' accepted_samples=100 rejected_samples=0 quality=PROPOSAL_ONLY_NOT_APPLIED'
        with patch.object(Path, 'read_text', return_value='\n'.join(lines+[summary])):
            self.assertTrue(a.read_captures('capture.txt')[0]['fit']['eligible'])
        with patch.object(Path, 'read_text', return_value='\n'.join(lines+[summary.replace('PROPOSAL_ONLY_NOT_APPLIED','configuration_changed_or_dropped')])):
            self.assertFalse(a.read_captures('capture.txt')[0]['fit']['eligible'])
    def test_insufficient(self):
        self.assertFalse(a.consensus([capture(i) for i in range(1,5)])['valid'])


def segmented_capture(i, noise_axis=None):
    c=capture(i);c['meta']['capture_id']=i*15000000;c['meta']['mode']='SEGMENTED';rows=[]
    for t in range(40000,14000000,40000):
        phase=a.segment_phase(t)
        r=.012*math.sin(t*.00001) if phase=='ROLL_FIT' else 0
        p=.015*math.cos(t*.000013) if phase=='PITCH_FIT' else 0
        x,y=1000*r+100*p,-80*r+800*p
        if noise_axis==0:x+=20*math.sin(t*.000037)
        if noise_axis==1:y+=20*math.cos(t*.000037)
        if phase=='TRANSFER_IGNORED':r,p,x,y=5*math.sin(t*.00003),7*math.cos(t*.000023),30000*math.cos(t*.00011),-30000*math.sin(t*.00013)
        v=dict(timestamp_us=i*15000000+t,interval_start_us=i*15000000+t-40000,elapsed_us=t,phase=phase,mode='SEGMENTED',flow_dt_s=.04,delta_roll_rad=r,delta_pitch_rad=p,corrected_x=x,corrected_y=y,attitude_roll_rad=0,attitude_pitch_rad=0,calibration_valid=1,flow_timing_valid=1,gyro_timing_valid=1,bias_x=1,bias_y=2)
        v['fit_window']=int(a.active_row(v));rows.append(v)
    c.update(rows=rows,fit=a.fit(rows,segmented=True));return c

class SegmentedTests(unittest.TestCase):
    def test_active_windows_and_whole_comparison(self):
        c=segmented_capture(1);self.assertTrue(c['fit']['eligible']);self.assertEqual(c['fit']['accepted'],148)
        self.assertFalse(a.fit(c['rows'])['eligible'])
        for k,expected in zip(c['fit']['k'],(1000,100,-80,800)):self.assertAlmostEqual(k,expected)
        self.assertLess(max(c['fit']['excitation']),.02)
    def test_boundaries(self):
        c=segmented_capture(1)
        for t,expected in [(1000000,False),(1040000,True),(4000000,False),(8000000,False),(8040000,True),(11000000,False)]:
            v=next(v for v in c['rows'] if v['elapsed_us']==t);self.assertEqual(a.active_row(v),expected)
    def test_holdout_and_bad_axis(self):
        cs=[segmented_capture(i) for i in range(1,6)];r=a.consensus(cs);self.assertTrue(r['valid'])
        self.assertTrue(a.validate(cs,r,segmented_capture(6))['eligible']);self.assertEqual(len(cs),5)
        for axis in (0,1):self.assertFalse(a.validate(cs,r,segmented_capture(6,axis))['eligible'])
    def test_parser_settle_and_metadata(self):
        c=segmented_capture(1);lines=['FLOWROT,'+','.join(f'{k}={v}' for k,v in row.items()) for row in c['rows']]
        summary='FLOWROT FIT '+ ' '.join(f'{k}={v}' for k,v in c['meta'].items())+' stored_rows=349 accepted_samples=148 rejected_samples=0 quality=PROPOSAL_ONLY_NOT_APPLIED'
        def parsed(settle,raw=lines):
            with patch.object(Path,'read_text',return_value='\n'.join(raw+[f'FLOWROT SEGMENTS settle_passed={settle}',summary])):
                return a.read_captures('capture.txt')[0]
        self.assertTrue(parsed(1)['fit']['eligible'])
        self.assertEqual(parsed(0)['fit']['reason'],'pitch_settle_failed')
        bad=lines.copy();bad[110]=bad[110].replace('fit_window=0','fit_window=1')
        self.assertEqual(parsed(1,bad)['fit']['reason'],'segment_metadata_mismatch')
        self.assertFalse(parsed(1,lines[:-1])['fit']['eligible'])
        incomplete=summary.replace('quality=PROPOSAL_ONLY_NOT_APPLIED','status=INCOMPLETE quality=pitch_settle_failed')
        with patch.object(Path,'read_text',return_value='\n'.join(lines+['FLOWROT SEGMENTS settle_passed=0',incomplete])):
            result=a.read_captures('capture.txt')[0]['fit']
            self.assertTrue(result['incomplete']);self.assertFalse(result['eligible']);self.assertNotIn('k',result)


if __name__=='__main__':unittest.main()
