"""Change IDs (EEPROM addr 7) with torque off, collision-free order; LEDs off. No motion."""
from dynamixel_sdk import PortHandler, PacketHandler
p = PortHandler("/dev/kitoru_opencr"); p.openPort(); p.setBaudRate(1000000); h = PacketHandler(2.0)
plan = [(1, 3), (4, 2), (8, 6), (11, 5), (10, 4)]   # R_hip_pitch, R_hip_roll, R_ankle_roll, R_ankle_pitch, R_knee
for old, new in plan:
    h.write1ByteTxRx(p, old, 65, 0)
    t, r, e = h.read1ByteTxRx(p, old, 64)
    if r != 0 or t != 0:
        print(f"skip ID {old}: torque {t} comm {r}"); continue
    _, r2 = h.ping(p, new)[1:] if False else (None, h.ping(p, new)[1])
    if r2 == 0:
        print(f"skip ID {old}: target {new} already answers"); continue
    r, e = h.write1ByteTxRx(p, old, 7, new)
    m, r3, _ = h.ping(p, new)
    print(f"ID {old} -> {new}: write comm {r} err {e}, ping new {'ok model '+str(m) if r3 == 0 else 'FAIL'}")
p.closePort()
