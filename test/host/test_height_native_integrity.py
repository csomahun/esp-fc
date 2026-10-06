"""Run after native C++ suite creates .pio/height-native-test.hrp and host decoder is built."""
import pathlib, subprocess, unittest
ROOT=pathlib.Path(__file__).resolve().parents[2]
class NativeIntegrity(unittest.TestCase):
 def check(self,data,success):
  src=ROOT/'.pio/height-integrity-input.hrp';src.write_bytes(data)
  p=subprocess.run([str(ROOT/'.pio/height_native_replay.exe'),str(src),str(ROOT/'.pio/height-integrity-output.csv')],capture_output=True,text=True)
  self.assertEqual(p.returncode==0,success,p.stdout+p.stderr)
 def setUp(self):self.data=(ROOT/'.pio/height-native-test.hrp').read_bytes()
 def test_complete(self):self.check(self.data,True)
 def test_truncated_footer(self):self.check(self.data[:-1],False)
 def test_missing_footer(self):self.check(self.data[:-16],False)
 def test_checksum(self):
  b=bytearray(self.data);b[-5]^=1;self.check(b,False)
 def test_dropped(self):
  b=bytearray(self.data);b[-9]=1;self.check(b,False)
 def test_aborted(self):
  b=bytearray(self.data);b[-1]=3;self.check(b,False)
 def test_trailing_bytes(self):self.check(self.data+b'x',False)
if __name__=='__main__':unittest.main()
