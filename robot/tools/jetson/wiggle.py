"""One joint: torque on at current pose, +DEG, -DEG, back, torque off. Low PWM, slow profile.
usage: wiggle.py <id> [deg=8]"""
import sys, time
from dynamixel_sdk import PortHandler, PacketHandler
ID = int(sys.argv[1]); DEG = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
assert 0 < DEG <= 10
p = PortHandler("/dev/kitoru_opencr"); p.openPort(); p.setBaudRate(1000000); h = PacketHandler(2.0)
def r4(a):
    v, c, e = h.read4ByteTxRx(p, ID, a); return v - (1 << 32) if v > 0x7FFFFFFF else v
mode, _, _ = h.read1ByteTxRx(p, ID, 11)
if mode != 3:
    h.write1ByteTxRx(p, ID, 64, 0); h.write1ByteTxRx(p, ID, 11, 3)        # position mode (EEPROM, torque off)
h.write2ByteTxRx(p, ID, 100, 300)          # Goal PWM 300/885 (~34 %)
h.write4ByteTxRx(p, ID, 108, 20)           # profile accel
h.write4ByteTxRx(p, ID, 112, 50)           # profile velocity 50 x 0.229 rpm = 1.2 rad/s
start = r4(132); h.write4ByteTxRx(p, ID, 116, start)
h.write1ByteTxRx(p, ID, 64, 1)
tk = round(DEG / 0.088)
out = []
try:
    for tgt in (start + tk, start - tk, start):
        h.write4ByteTxRx(p, ID, 116, tgt)
        t0 = time.time()
        while time.time() - t0 < 3.0:
            time.sleep(0.05)
            mv, _, _ = h.read1ByteTxRx(p, ID, 122)
            if not mv and time.time() - t0 > 0.3: break
        pos = r4(132); al, _, _ = h.read1ByteTxRx(p, ID, 70); tmp, _, _ = h.read1ByteTxRx(p, ID, 146)
        out.append(f"목표 {(tgt-start)*0.088:+.1f}° 도착 {(pos-start)*0.088:+.1f}° (경고 {al}, {tmp} °C)")
        if al: break
finally:
    h.write1ByteTxRx(p, ID, 64, 0)
    p.closePort()
print(f"ID {ID}: " + " | ".join(out) + " → 토크 끔")
