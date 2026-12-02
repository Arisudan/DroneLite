#include <math.h>
#include <string.h>
#include "ekf/kinematic_filter.h"
static kinematicFilter_t F;
void h_init(float flow_var) { kinematicFilterInit(&F); kinematicFilterSetFlowVelocityVariances(&F, flow_var, flow_var); F.state.raw[5] = 0; }
void h_set_P(float v) { kinematicFilterSetStateCovarianceDiagonal(&F, v); }
void h_set_Q(float v) { kinematicFilterSetProcessNoiseDiagonal(&F, v); }
void h_predict(float ax, float ay, float az, float qw, float qx, float qy, float qz, float dt) { kinematicFilterPredictInputs(&F, ax, ay, az, qw, qx, qy, qz, dt); }
void h_flow(float vx, float vy, float qw, float qx, float qy, float qz, float scale) { quaternion_t q = {.w = qw, .x = qx, .y = qy, .z = qz}; kinematicFilterUpdateFlowVelocity(&F, vx, vy, &q, scale); }
void h_baro_z(float z) { kinematicFilterUpdatePositionZRaw(&F, &z); }
void h_state(float *out) { for (int i = 0; i < KINEMATIC_STATE_DIM; i++) out[i] = F.state.raw[i]; }
float h_P(int i, int j) { return F.P[i * KINEMATIC_ERROR_DIM + j]; }
void h_body(float qw, float qx, float qy, float qz, float *out) {          /* the firmware getter: R(q)*state velocity, forward = py, right = px */
  const float q[4] = {qw, qx, qy, qz}; const float *st = F.state.raw;
  const float px = (2*q[0]*q[3] + 2*q[1]*q[2])*st[4] + (-2*q[0]*q[2] + 2*q[1]*q[3])*st[5] + (q[1]*q[1] - q[2]*q[2] + q[0]*q[0] - q[3]*q[3])*st[3];
  const float py = (-2*q[0]*q[3] + 2*q[1]*q[2])*st[3] + (2*q[0]*q[1] + 2*q[2]*q[3])*st[5] + (-q[1]*q[1] + q[2]*q[2] + q[0]*q[0] - q[3]*q[3])*st[4];
  out[0] = py; out[1] = px;
}
