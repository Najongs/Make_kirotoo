"""Torque OFF; record each joint's min/max (unwrapped across 0/4095) while a person moves the joints by hand."""
import sys, time, json
from dynamixel_sdk import PortHandler, PacketHandler
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 180
p = PortHandler("/dev/kitoru_opencr"); p.openPort(); p.setBaudRate(1000000); h = PacketHandler(2.0)
N = {2: "R_hip_roll", 3: "R_hip_pitch", 4: "R_knee", 5: "R_ankle_pitch", 6: "R_ankle_roll"}
for i in N: h.write1ByteTxRx(p, i, 64, 0)
sg = lambda v: v - (1 << 32) if v > 0x7FFFFFFF else v   # torque-off position can go below 0 (reads 0xFFFF....)
raw = {i: sg(h.read4ByteTxRx(p, i, 132)[0]) for i in N}
start = dict(raw); un = dict(raw); lo = dict(raw); hi = dict(raw)
t0 = time.time(); last = 0
while time.time() - t0 < DUR:
    for i in N:
        v, c, _ = h.read4ByteTxRx(p, i, 132)
        if c != 0: continue
        v = sg(v)
        d = v - raw[i]
        if d > 2048: d -= 4096
        if d < -2048: d += 4096
        raw[i] = v; un[i] += d; lo[i] = min(lo[i], un[i]); hi[i] = max(hi[i], un[i])
    if time.time() - last > 10:
        last = time.time()
        print(f"{time.time()-t0:5.0f}s " + "  ".join(f"{N[i]} {(lo[i]-start[i])*0.0879:+.0f}/{(hi[i]-start[i])*0.0879:+.0f}" for i in N), flush=True)
    time.sleep(0.02)
res = {N[i]: dict(id=i, start_tick=start[i], min_tick=lo[i], max_tick=hi[i], min_deg=round((lo[i]-start[i])*0.0879, 1),
                  max_deg=round((hi[i]-start[i])*0.0879, 1), end_tick=raw[i]) for i in N}
json.dump(res, open("/home/rotic/kitoru/calib_result.json", "w"), indent=1)
print("RESULT", json.dumps(res))
p.closePort()
