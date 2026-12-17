import serial, time, sys

port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
dur  = float(sys.argv[2]) if len(sys.argv) > 2 else 25
out  = sys.argv[3] if len(sys.argv) > 3 else '/tmp/serial_cap.log'
reset = (len(sys.argv) > 4 and sys.argv[4] == 'reset')

s = serial.Serial(port, 115200, timeout=1)
if reset:
    s.setDTR(False); s.setRTS(True); time.sleep(0.1); s.setRTS(False)
t0 = time.time()
with open(out, 'wb') as f:
    while time.time() - t0 < dur:
        d = s.read(4096)
        if d:
            f.write(d); f.flush()
s.close()
print('captured', out)
