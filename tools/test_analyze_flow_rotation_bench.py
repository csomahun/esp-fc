import unittest
from unittest.mock import patch
from pathlib import Path
import analyze_flow_rotation_bench as b

class BenchTests(unittest.TestCase):
    def rows(self,axis=0,sign=1):
        return [dict(delta_roll=(i-10)*.003 if axis==0 else 0,delta_pitch=(i-10)*.003 if axis==1 else 0,corrected_x=sign*(-9192.99*(i-10)*.003) if axis==0 else 0,corrected_y=sign*(9369.13*(i-10)*.003) if axis==1 else 0) for i in range(21)]
    def test_fixed_perfect_both_axes(self):
        for axis,label in enumerate(('ROLL','PITCH')):
            m=b.metrics(self.rows(axis),label,b.MODELS['DIAGONAL'])
            self.assertEqual(m['category'],'ROTATION_BENCH_PASS');self.assertAlmostEqual(m['main_ratio'],0)
    def test_wrong_sign_and_overcompensation(self):
        self.assertEqual(b.metrics(self.rows(sign=-1),'ROLL',b.MODELS['DIAGONAL'])['category'],'ROTATION_BENCH_FAIL')
        self.assertEqual(b.metrics(self.rows(),'ROLL',(-20000,0,0,9369))['category'],'ROTATION_BENCH_FAIL')
    def test_insufficient_and_axis_isolation(self):
        self.assertEqual(b.metrics(self.rows()[:3],'ROLL',b.MODELS['FULL'])['category'],'ROTATION_BENCH_MARGINAL')
        self.assertEqual(b.metrics(self.rows(),'PITCH',b.MODELS['FULL'])['n'],0)
        self.assertFalse(b.analyze([])['bench_screen_pass'])
    def test_independent_trials_and_selection(self):
        with patch.object(Path, 'read_text') as read:
            paths=[]; contents={}
            for trial,axis in enumerate(('ROLL','ROLL','PITCH','PITCH')):
                lines=[]
                for i in range(20):
                    angle=(i-10)*.002
                    x=round(-9192.99*angle) if axis=='ROLL' else 0
                    y=round(9369.13*angle) if axis=='PITCH' else 0
                    lines.append(f'FLOWTIME sequence={trial*100+i} frame_poll_us={(trial*100+i)*40000} raw_x={x} raw_y={y} bias_x=0 bias_y=0 corrected_x={x} corrected_y={y} delta_roll={angle if axis=="ROLL" else 0} delta_pitch={angle if axis=="PITCH" else 0} timing_valid=1 coverage_valid=1 gyro_coverage_valid=1 bias_valid=1')
                path=Path(f'{trial}.txt');contents[str(path)]='\n'.join(lines);paths.append((axis,path))
            read.side_effect=[contents[str(path)] for axis,path in paths]
            result=b.analyze(paths)
            self.assertTrue(result['bench_screen_pass']);self.assertTrue(result['selection'].startswith('DIAGONAL'))
            read.side_effect=[contents[str(path)] for axis,path in paths[:2]]
            self.assertFalse(b.analyze(paths[:2])['bench_screen_pass'])
            read.side_effect=[contents[str(paths[i][1])] for i in (0,0,2,2)]
            self.assertFalse(b.analyze([paths[0],paths[0],paths[2],paths[2]])['bench_screen_pass'])

    def test_parser_validity_duplicate_old_trace(self):
        line='FLOWTIME sequence=1 frame_poll_us=40000 raw_x=10 raw_y=20 bias_x=1 bias_y=2 corrected_x=9 corrected_y=18 delta_roll=.01 delta_pitch=0 timing_valid=1 coverage_valid=1 gyro_coverage_valid=1 bias_valid=1 physical_rx_us=UNKNOWN exposure_us=UNKNOWN'
        rows,excluded=b.parse(line+'\n'+line);self.assertEqual(len(rows),1);self.assertEqual(excluded['duplicate'],1)
        for bad in (line.replace('bias_valid=1','bias_valid=0'),line.replace('gyro_coverage_valid=1',''),line.replace('corrected_x=9','corrected_x=nan')):
            self.assertEqual(len(b.parse(bad)[0]),0)

if __name__=='__main__':unittest.main()

