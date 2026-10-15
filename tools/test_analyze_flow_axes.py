from unittest.mock import patch
import unittest
from pathlib import Path
import analyze_flow_axes as a

class AnalyzerTests(unittest.TestCase):
    def test_preamble_and_quotes(self):
        fixture='"debug_mode","73"\n"loopIteration","time","debug[0]"\n0,100000,3\n1,140000,4\n'
        with patch.object(Path,'read_text',return_value=fixture):
            meta,rows=a.read_csv('flight.csv')
        self.assertEqual(meta['debug_mode'],'73')
        self.assertEqual(len(rows),2)
        self.assertEqual(rows[1]['debug[0]'],4)
    def test_stale_values_not_velocity(self):
        row={'time':0, **{f'debug[{i}]':123 for i in range(8)}}
        row['debug[7]']=0
        decoded=a.decode([row],73)[0]
        self.assertNotIn('velocity_right',decoded)
        self.assertNotIn('translation_x',decoded)
        self.assertFalse(decoded['estimator_valid'])
    def test_modes_are_not_interchangeable(self):
        row={'time':0, **{f'debug[{i}]':i for i in range(8)}}
        decoded=a.decode([row],74)[0]
        self.assertEqual(decoded['translation_y'],7)
        self.assertNotIn('height_m',decoded)
    def test_unknowns_reported(self):
        result=a.report([{'time':0},{'time':40000}],73)
        self.assertIn('UNAVAILABLE',result)
        self.assertIn('NOT established fixed',result)
    def test_correlations_and_statistics(self):
        self.assertAlmostEqual(a.correlation([(i,2*i) for i in range(10)]),1)
        self.assertIsNone(a.correlation([(i,3) for i in range(10)]))
        self.assertIn('median=2',a.stats([1,2,3]))
    def test_blackbox_flags(self):
        row={'time':0, **{f'debug[{i}]':0 for i in range(8)}}
        row.update({'debug[0]':250,'debug[1]':-500,'debug[6]':260,'debug[7]':1|(11<<3)})
        r=a.decode([row],70)[0]
        self.assertAlmostEqual(r['velocity_right'],.25)
        self.assertTrue(r['pilot_override'])
        self.assertTrue(r['roll_saturated'])

if __name__=='__main__':unittest.main()
