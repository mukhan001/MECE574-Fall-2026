# Joint solutions of the inbound rack slots for every random rack pose used in the experiments (seeds 0..N-1).
import json, sys
from lab_station import *
N = int(sys.argv[1]) if len(sys.argv) > 1 else 20
RDK, R, T, P = build(1); out = {}; bad = 0
for seed in range(N):
    P, pose = layout(seed); out[seed] = {"pose": pose}
    for i in range(24):
        q = [ik(R["R1"], T["R1"], P[f"IN{i}"][1], z, -15) for z in (APP_Z, GRIP_Z)]
        bad += any(x is None for x in q); out[seed][f"IN{i}"] = q
json.dump(out, open(os.path.join(D, "joints_racks.json"), "w"))
print("rack poses", N, "slots", 24*N, "unreachable", bad)
