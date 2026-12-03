/* COPY of ekf_host.c + exact replica of kinematicEstimatorUpdateFromOpticalflow (flight/kinematic_estimator.c ~503-590, MTF build) incl. the real flight/estimator_gates.c.
 * Extras (experiment knobs, NOT firmware): g_gate_on, g_qscale_on, g_varmult, g_gate_ms, avg (flow pre-averaging) are applied in h2_flow. SIMULATION ONLY. */
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include "ekf/kinematic_filter.h"
#include "flight/estimator_gates.h"
static kinematicFilter_t F; static egFlowGate_t G;
int g_gate_on = 1, g_qscale_on = 1; float g_varmult = 1.0f; float g_maxrange_cm = 600.0f;
void h_init(float flow_var) { kinematicFilterInit(&F); kinematicFilterSetFlowVelocityVariances(&F, flow_var, flow_var); egFlowGateInit(&G); }
void h_set_P(float v) { kinematicFilterSetStateCovarianceDiagonal(&F, v); }
void h_set_Q(float v) { kinematicFilterSetProcessNoiseDiagonal(&F, v); }
void h_set_Qvel(float v) { F.Q[3*KINEMATIC_ERROR_DIM+3] = v; F.Q[4*KINEMATIC_ERROR_DIM+4] = v; }
void h_set_opts(int gate_on, int qscale_on, float varmult) { g_gate_on = gate_on; g_qscale_on = qscale_on; g_varmult = varmult; }
void h_predict(float ax, float ay, float az, float qw, float qx, float qy, float qz, float dt) { kinematicFilterPredictInputs(&F, ax, ay, az, qw, qx, qy, qz, dt); }
void h_state(float *out) { for (int i = 0; i < KINEMATIC_STATE_DIM; i++) out[i] = F.state.raw[i]; }
float h_P(int i, int j) { return F.P[i * KINEMATIC_ERROR_DIM + j]; }
static float cl(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
/* returns 1 if the sample was applied, 0 if skipped/gated. sensor X=right, Y=forward (int16-valued floats, cm/s at 1 m). */
int h2_flow(float sx, float sy, float altCm, float quality, float groll, float gpitch, float gyaw, float qw, float qx, float qy, float qz) {
  float flowX = sx, flowY = sy;
  { const float fwd = flowY, left = -flowX; flowX = fwd; flowY = left; }
  const float yawRate = gyaw * 0.017453292f;
  if (egSkipFlow(yawRate)) return 0;
  float qualityScale = 1.0f;
  if (g_qscale_on) { const float qn = cl(quality / 255.0f, 0, 1), qe = 1.0f - qn; qualityScale = 1.0f + 4.0f * qe * qe; }
  float dn = 1.0f; if (altCm > 0) { const float n = cl(altCm / g_maxrange_cm, 0, 1); dn = 1.0f + 2.5f * n * n; }   /* kinematicEstimatorGetDistanceVarianceScale(rawAltitudeCm) */
  const float ofScale = cl(qualityScale * dn, 1.0f, 20.0f);
  const float vs = cl(egFlowVarianceScale(ofScale, groll, gpitch) * egFlowYawScale(yawRate), 1.0f, 1500.0f) * g_varmult;
  const float mx = flowX * altCm * 0.0001f, my = flowY * altCm * 0.0001f;
  const float q[4] = {qw, qx, qy, qz}; const float *st = F.state.raw;
  const float px = (2*q[0]*q[3] + 2*q[1]*q[2])*st[4] + (-2*q[0]*q[2] + 2*q[1]*q[3])*st[5] + (q[1]*q[1] - q[2]*q[2] + q[0]*q[0] - q[3]*q[3])*st[3];
  const float py = (-2*q[0]*q[3] + 2*q[1]*q[2])*st[3] + (2*q[0]*q[1] + 2*q[2]*q[3])*st[5] + (-q[1]*q[1] + q[2]*q[2] + q[0]*q[0] - q[3]*q[3])*st[4];
  if (g_gate_on && isfinite(px) && isfinite(py) && !egFlowGate(&G, mx, my, px, py)) return 0;
  quaternion_t qq = {.w = qw, .x = qx, .y = qy, .z = qz};
  kinematicFilterUpdateFlowVelocity(&F, mx, my, &qq, vs);
  return 1;
}
/* direct (already in m/s, forward/left) update with an explicit variance scale: used by the proposed-patch variants */
void h2_flow_direct(float mx, float my, float vs, float qw, float qx, float qy, float qz) { quaternion_t qq = {.w = qw, .x = qx, .y = qy, .z = qz}; kinematicFilterUpdateFlowVelocity(&F, mx, my, &qq, vs); }
void h_body(float qw, float qx, float qy, float qz, float *out) {  /* firmware getter kinematicEstimatorGetBodyVelocity */
  const float q[4] = {qw, qx, qy, qz}; const float *st = F.state.raw;
  const float px = (2*q[0]*q[3] + 2*q[1]*q[2])*st[4] + (-2*q[0]*q[2] + 2*q[1]*q[3])*st[5] + (q[1]*q[1] - q[2]*q[2] + q[0]*q[0] - q[3]*q[3])*st[3];
  const float py = (-2*q[0]*q[3] + 2*q[1]*q[2])*st[3] + (2*q[0]*q[1] + 2*q[2]*q[3])*st[5] + (-q[1]*q[1] + q[2]*q[2] + q[0]*q[0] - q[3]*q[3])*st[4];
  out[0] = px; out[1] = -py;   /* v4.9.1 getter: forward = px, right = -py (the original ekf_host.c line was stale) */
}
