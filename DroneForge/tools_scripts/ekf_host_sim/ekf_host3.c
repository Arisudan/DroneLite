/* SIMULATION ONLY: ekf_host2.c + extra process noise knobs. The firmware build has KINEMATIC_HAS_SYMBOLIC_Q=1: filter->Q is IGNORED, Q is the symbolic Q_fun (vel var dt^2 per step, accel-bias Q = 0).
 * h3_predict adds after each predict: P[ib,ib] += qb*dt (accel bias x,y,z random walk, (m/s^2)^2/s) and P[iv,iv] += qv*dt (velocity x,y, (m/s)^2/s). */
#include "ekf_host2.c"
void h3_predict(float ax, float ay, float az, float qw, float qx, float qy, float qz, float dt, float qb, float qv) {
  kinematicFilterPredictInputs(&F, ax, ay, az, qw, qx, qy, qz, dt);
  const int N = KINEMATIC_ERROR_DIM;
  if (qb > 0) { F.P[7*N+7] += qb*dt; F.P[8*N+8] += qb*dt; F.P[9*N+9] += qb*dt; }
  if (qv > 0) { F.P[3*N+3] += qv*dt; F.P[4*N+4] += qv*dt; }
}
float h3_bias(int i) { return F.state.raw[7+i]; }
