"""Frame test (2026-12-02): the real EKF code with the flow sensor (X = right, Y = forward) fed unrotated into a filter whose body frame is Betaflight x = forward, y = left, z = up. Run after building libekf_host.so (see sim.py)."""
import ctypes, math, numpy as np
L = ctypes.CDLL("./libekf_host.so"); fl = ctypes.c_float
L.h_init.argtypes = [fl]; L.h_predict.argtypes = [fl]*8; L.h_flow.argtypes = [fl]*7; L.h_body.argtypes = [fl]*4 + [ctypes.POINTER(fl)]
G = 9.80665
def slide(direction, mode, flow_scale=3.3, flow_sigma=0.12, acc_sigma=1.0, att_err_deg=1.0, seed=1, yaw_deg=0.0, hz=25, dist=0.5, T=3.0):
    """A hand slide of `dist` m in `direction` ('forward' | 'right') over T s (smooth bell speed), 4 s of stillness around it.
    Frames of the FILTER (Betaflight): body x = forward, y = left, z = up. The flow sensor reads X = right, Y = forward.
    mode 'current'  : flow fed as (sensor X, sensor Y), outputs forward = py, right = px   (the firmware today)
    mode 'rotated'  : flow fed as (sensor Y, -sensor X) = (forward, left), outputs forward = px, right = -py"""
    rng = np.random.default_rng(seed); L.h_init(0.01)
    psi = math.radians(yaw_deg); qt = (math.cos(psi/2), 0.0, 0.0, math.sin(psi/2)); e = math.radians(att_err_deg)
    def qmul(a, b): return (a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2], a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0])
    qest = qmul(qt, (math.cos(e/2), math.sin(e/2), 0, 0)); c, s = math.cos(psi), math.sin(psi); Rbw = np.array([[c, -s], [s, c]])    # body (x fwd, y left) -> world (x, y)
    d = np.array([1.0, 0.0]) if direction == "forward" else np.array([0.0, -1.0])                                                   # body-frame direction: forward = +x, right = -y(left)
    t0 = 2.0
    def vel(t):                                                                                                                       # bell-shaped speed, integral = dist
        x = (t - t0) / T
        if x < 0 or x > 1: return 0.0, 0.0
        v = dist * 30 * x**2 * (1 - x)**2 / T; a = dist * 30 * (2*x*(1-x)**2 - 2*x**2*(1-x)) / T**2; return v, a
    dt = 0.002; n = int((t0 + T + 3) / dt); fe = int(1 / (hz * dt)); out = (fl * 2)(); est = []; tru = []; tt = []
    for k in range(n):
        t = k * dt; v, a = vel(t); a_w = Rbw @ (d * a); a_body = Rbw.T @ a_w
        L.h_predict(a_body[0] + rng.normal(0, acc_sigma), a_body[1] + rng.normal(0, acc_sigma), G + rng.normal(0, acc_sigma), *qest, dt)
        if k % fe == 0:
            vb = d * v                                          # true body velocity (forward, left)
            sx, sy = -vb[1] + rng.normal(0, flow_sigma), vb[0] + rng.normal(0, flow_sigma)       # the sensor: X = right = -left, Y = forward
            if mode == "current": L.h_flow(sx, sy, *qt, flow_scale)
            else: L.h_flow(sy, -sx, *qt, flow_scale)
        if k % 10 == 0:
            L.h_body(*qest, out)                                # firmware getter: out[0] = py, out[1] = px  (forward, right) in the CURRENT convention
            px, py = out[1], out[0]
            if mode == "current": ef, er = py, px
            else: ef, er = px, -py
            est.append((ef, er)); tru.append(d * v * np.array([1, -1]) if False else ((v if direction == "forward" else 0.0), (v if direction == "right" else 0.0))); tt.append(t)
    est = np.array(est); tru = np.array(tru); dtl = tt[1] - tt[0]
    return est.sum(0) * dtl, tru.sum(0) * dtl
if __name__ == "__main__":
    print("hand slide of 0.5 m in 3 s, flow quality scale 3.3 (like the bench: q ~ 60/255), accel noise 1 m/s2, attitude error 1 deg")
    print("%-28s %-10s %-26s %-26s" % ("direction", "true (F,R)", "EKF today (F,R) integral", "EKF with the flow rotated (F,R)"))
    for direction in ("forward", "right"):
        for yaw in (0.0, 45.0):
            r = {m: np.mean([slide(direction, m, yaw_deg=yaw, seed=s)[0] for s in (1, 2, 3, 4)], axis=0) for m in ("current", "rotated")}
            tr = slide(direction, "current", yaw_deg=yaw)[1]
            print("%-28s (%+.2f,%+.2f)  (%+.2f, %+.2f)            (%+.2f, %+.2f)" % (f"{direction}, yaw {yaw:.0f} deg", tr[0], tr[1], r["current"][0], r["current"][1], r["rotated"][0], r["rotated"][1]))
