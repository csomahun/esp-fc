"""Dedicated serial recorder; requires pyserial. Disconnect Configurator first.
No flashing or configuration changes. Wait for ground calibration beforehand.
"""
import argparse, pathlib, struct, time
import serial
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('port');p.add_argument('output');p.add_argument('--seconds',type=int,default=10);p.add_argument('--baud',type=int,default=115200)
a=p.parse_args()
if not 1<=a.seconds<=60:p.error('seconds must be 1..60')
s=serial.Serial(port=None,baudrate=a.baud,timeout=.1);s.dtr=False;s.rts=False;s.port=a.port;s.open()
try:
    s.write(b'#');time.sleep(.4);s.reset_input_buffer()
    s.write(('\rheight_native_capture %d\r'%a.seconds).encode())
    buf=bytearray();deadline=time.monotonic()+a.seconds+20;started=False;pos=4;done=False
    while time.monotonic()<deadline and not done:
        buf.extend(s.read(max(1,s.in_waiting)))
        if not started:
            i=buf.find(b'HRP1')
            if i<0:continue
            del buf[:i];started=True
        while pos+3<=len(buf):
            kind,n=struct.unpack_from('<BH',buf,pos)
            if pos+3+n>len(buf):break
            pos+=3+n
            if kind==255:done=True;break
    if not started:raise RuntimeError('Capture did not start: '+buf.decode(errors='replace'))
    pathlib.Path(a.output).write_bytes(buf[:pos] if done else buf)
    if not done:raise RuntimeError('Incomplete recording saved; cannot replay as exact. Check port bandwidth.')
    count,drop,checksum,result=struct.unpack_from('<IIIB',buf,pos-13)
    print(f'Saved {a.output}: records={count}, dropped={drop}, result={result}')
    if drop or result:raise RuntimeError('Recording rejected (0=complete,1=overflow,2=armed,3=cancel,4=config,5=baseline).')
    print('Run matching-source height_native_replay to validate checksum and observer outputs.')
finally:s.close()
