import sys, pickle
sys.path.insert(0, "/home/htic/Music/DroneForge/software/pc")
from nimbus_gcs import bfl
lg = bfl.Log(sys.argv[1]); lg.decode()
pickle.dump(dict(hdr=lg.hdr, names=lg.names, rows=lg.rows, events=lg.events, corrupt=lg.corrupt, counts=lg.counts), open(sys.argv[2], "wb"))
print(lg.counts, lg.corrupt, len(lg.rows)); print(lg.names)
for k in ("acc_1G","gyro_scale","looptime","debug_mode","motorOutput","Firmware revision","rcRate"): print(k, lg.hdr.get(k))
print(lg.events[:10])
