// SPDX-License-Identifier: MIT
// Closed-loop sim of FlightCore on a rigid body mounted on a 3-axis gimbal
// pivoting at the CG. Attitude dynamics only, so the accelerometer always
// sees gravity, like on a test stand. Motor lag, gyro noise and bias, accel
// noise, 1 kHz.
//
// Writes closed_loop.csv, estimator.csv and antiwindup.csv to out_dir and
// exits non-zero if any metric is out of limits, so ctest can run it.
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "attitude_core/attitude_core.hpp"

using namespace attcore;

namespace {

struct QuadParams {
  float arm_xy = 0.0884f;   // motor x/y offset [m] (250 mm diagonal)
  float t_max = 8.0f;       // max thrust per motor [N]
  float k_yaw = 0.016f;     // yaw torque / thrust [m]
  Vec3 inertia{0.0045f, 0.0045f, 0.008f};  // [kg m^2]
  float motor_tau = 0.02f;  // first-order motor lag [s]
};

class QuadRig {
 public:
  explicit QuadRig(const QuadParams& p) : p_(p) {}

  Quat q{};
  Vec3 w{};  // body rate [rad/s]
  std::array<float, 4> thrust{};

  // Same motor order as the mixer. spin +1 = CCW, reaction torque +z.
  void step(const std::array<float, 4>& cmd, const Vec3& tau_dist, float dt) {
    static constexpr float sx[4] = {1, -1, 1, -1};
    static constexpr float sy[4] = {1, -1, -1, 1};
    static constexpr float spin[4] = {1, 1, -1, -1};
    Vec3 tau = tau_dist;
    for (int i = 0; i < 4; ++i) {
      const float target = p_.t_max * clamp(cmd[i], 0.0f, 1.0f);
      thrust[i] += (target - thrust[i]) * (dt / (p_.motor_tau + dt));
      // r x F with F = (0, 0, -T):  tau_x = -y T,  tau_y = x T
      tau.x += -sy[i] * p_.arm_xy * thrust[i];
      tau.y += sx[i] * p_.arm_xy * thrust[i];
      tau.z += spin[i] * p_.k_yaw * thrust[i];
    }
    const Vec3 Jw = w.cwise(p_.inertia);
    const Vec3 wdot = (tau - w.cross(Jw)).cwise(
        Vec3{1.0f / p_.inertia.x, 1.0f / p_.inertia.y, 1.0f / p_.inertia.z});
    w += wdot * dt;
    q = (q * Quat::from_rotation_vector(w * dt)).normalized();
  }

 private:
  QuadParams p_;
};

struct ImuModel {
  Vec3 gyro_bias{0.02f, -0.015f, 0.01f};  // ~1 deg/s
  float gyro_noise = 0.003f;               // rad/s 1-sigma
  float accel_noise = 0.05f;               // m/s^2 1-sigma
  std::mt19937 rng{42};

  ImuSample sample(const Quat& q, const Vec3& w, uint64_t t_us) {
    std::normal_distribution<float> ng(0.0f, gyro_noise), na(0.0f, accel_noise);
    ImuSample s;
    s.gyro = w + gyro_bias + Vec3{ng(rng), ng(rng), ng(rng)};
    s.accel = q.rotate_inverse({0.0f, 0.0f, -kGravity}) + Vec3{na(rng), na(rng), na(rng)};
    s.t_us = t_us;
    return s;
  }
};

struct StepMetrics {
  float rise_s = NAN;      // 10 -> 90 %
  float overshoot_pct = 0;
  float settle_s = NAN;    // stays within band
  float ss_err = 0;        // mean |error| over the last 0.3 s
};

StepMetrics step_metrics(const std::vector<float>& t, const std::vector<float>& y, float t0,
                         float t1, float y0, float y1, float band) {
  StepMetrics m;
  const float a = y1 - y0;
  float t10 = NAN, t90 = NAN, peak = 0, last_out = t0;
  float err_sum = 0;
  int err_n = 0;
  for (size_t i = 0; i < t.size(); ++i) {
    if (t[i] < t0 || t[i] > t1) continue;
    const float frac = (y[i] - y0) / a;
    if (std::isnan(t10) && frac >= 0.1f) t10 = t[i];
    if (std::isnan(t90) && frac >= 0.9f) t90 = t[i];
    peak = std::fmax(peak, frac);
    if (std::fabs(y[i] - y1) > band) last_out = t[i];
    if (t[i] > t1 - 0.3f) {
      err_sum += std::fabs(y[i] - y1);
      ++err_n;
    }
  }
  m.rise_s = t90 - t10;
  m.overshoot_pct = std::fmax(0.0f, (peak - 1.0f) * 100.0f);
  m.settle_s = last_out - t0;
  m.ss_err = err_n ? err_sum / static_cast<float>(err_n) : NAN;
  return m;
}

int g_failures = 0;
FILE* g_metrics = nullptr;

void expect(bool ok, const char* what, double value, const char* limit) {
  std::printf("  [%s] %-38s %8.3f  (limit %s)\n", ok ? "PASS" : "FAIL", what, value, limit);
  if (g_metrics) std::fprintf(g_metrics, "%s,%s,%.4f,%s\n", ok ? "PASS" : "FAIL", what, value, limit);
  if (!ok) ++g_failures;
}

struct Setpoint {
  float roll_deg, pitch_deg, yaw_rate_dps, throttle;
  bool arm;
};

Setpoint schedule(float t) {
  Setpoint s{0, 0, 0, 0, false};
  if (t >= 1.2f) s.arm = true;
  if (t >= 1.5f) s.throttle = 0.35f;
  if (t >= 2.0f && t < 3.5f) s.roll_deg = 20.0f;
  if (t >= 4.5f && t < 6.0f) s.pitch_deg = -15.0f;
  if (t >= 7.0f && t < 8.0f) s.yaw_rate_dps = 90.0f;
  if (t >= 10.5f) {
    s.throttle = 0.85f;  // near full power: mixer must trade thrust for torque
    s.roll_deg = t < 12.0f ? 35.0f : 0.0f;
  }
  return s;
}

void run_closed_loop(const std::string& out_dir) {
  std::printf("\n== closed loop (gimbal rig, 1 kHz) ==\n");
  const float dt = 0.001f;
  const int substeps = 4;
  const float t_end = 13.5f;

  QuadParams qp;
  QuadRig rig(qp);
  ImuModel imu;
  FlightCoreConfig cfg;
  FlightCore core(cfg);
  PilotCommand cmd;

  FILE* f = std::fopen((out_dir + "/closed_loop.csv").c_str(), "w");
  if (!f) {
    std::perror("closed_loop.csv");
    ++g_failures;
    return;
  }
  std::fprintf(f,
               "t,state,roll,pitch,yaw,roll_est,pitch_est,yaw_est,roll_sp,pitch_sp,yaw_sp,"
               "p,q,r,p_sp,q_sp,r_sp,m1,m2,m3,m4,sat\n");

  std::vector<float> T, R, P, Y, Ysp;
  int max_loop_sat = 0;
  for (int k = 1; static_cast<float>(k) * dt <= t_end; ++k) {
    const float t = static_cast<float>(k) * dt;
    const uint64_t t_us = static_cast<uint64_t>(k) * 1000u;
    const Setpoint sp = schedule(t);
    cmd.roll = deg2rad(sp.roll_deg);
    cmd.pitch = deg2rad(sp.pitch_deg);
    cmd.yaw_rate = deg2rad(sp.yaw_rate_dps);
    cmd.throttle = sp.throttle;
    cmd.arm = sp.arm;
    cmd.t_us = t_us;

    const ImuSample s = imu.sample(rig.q, rig.w, t_us);
    const CoreOutput o = core.step(&s, cmd, false, t_us);
    if (o.sat.any()) ++max_loop_sat;

    // 0.25 N m roll disturbance for 50 ms
    const Vec3 dist = (t >= 9.0f && t < 9.05f) ? Vec3{0.25f, 0, 0} : Vec3{};
    for (int j = 0; j < substeps; ++j) rig.step(o.motor, dist, dt / substeps);

    const Vec3 e = rig.q.to_euler();
    const Vec3 ee = o.q.to_euler();
    const Vec3 es = o.q_sp.to_euler();
    std::fprintf(f,
                 "%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                 "%.3f,%.4f,%.4f,%.4f,%.4f,%u\n",
                 static_cast<double>(t), static_cast<int>(o.state),
                 static_cast<double>(rad2deg(e.x)), static_cast<double>(rad2deg(e.y)),
                 static_cast<double>(rad2deg(e.z)), static_cast<double>(rad2deg(ee.x)),
                 static_cast<double>(rad2deg(ee.y)), static_cast<double>(rad2deg(ee.z)),
                 static_cast<double>(rad2deg(es.x)), static_cast<double>(rad2deg(es.y)),
                 static_cast<double>(rad2deg(es.z)), static_cast<double>(rad2deg(rig.w.x)),
                 static_cast<double>(rad2deg(rig.w.y)), static_cast<double>(rad2deg(rig.w.z)),
                 static_cast<double>(rad2deg(o.rate_sp.x)),
                 static_cast<double>(rad2deg(o.rate_sp.y)),
                 static_cast<double>(rad2deg(o.rate_sp.z)), static_cast<double>(o.motor[0]),
                 static_cast<double>(o.motor[1]), static_cast<double>(o.motor[2]),
                 static_cast<double>(o.motor[3]), unsigned{o.sat.bits()});
    T.push_back(t);
    R.push_back(rad2deg(e.x));
    P.push_back(rad2deg(e.y));
    Y.push_back(rad2deg(e.z));
    Ysp.push_back(rad2deg(es.z));
  }
  std::fclose(f);

  const StepMetrics mr = step_metrics(T, R, 2.0f, 3.5f, 0.0f, 20.0f, 1.0f);
  expect(mr.rise_s < 0.30f, "roll 20deg: rise time 10-90% [s]", mr.rise_s, "< 0.30");
  expect(mr.overshoot_pct < 10.0f, "roll 20deg: overshoot [%]", mr.overshoot_pct, "< 10");
  expect(mr.settle_s < 0.8f, "roll 20deg: settling to +/-1deg [s]", mr.settle_s, "< 0.8");
  expect(mr.ss_err < 0.3f, "roll 20deg: steady-state |err| [deg]", mr.ss_err, "< 0.3");

  const StepMetrics mp = step_metrics(T, P, 4.5f, 6.0f, 0.0f, -15.0f, 1.0f);
  expect(mp.rise_s < 0.30f, "pitch -15deg: rise time 10-90% [s]", mp.rise_s, "< 0.30");
  expect(mp.overshoot_pct < 10.0f, "pitch -15deg: overshoot [%]", mp.overshoot_pct, "< 10");
  expect(mp.ss_err < 0.3f, "pitch -15deg: steady-state |err| [deg]", mp.ss_err, "< 0.3");

  // Yaw: setpoint ramps 90 deg over 1 s; check tracking 1 s after the ramp.
  float yaw_err = 0, dist_peak = 0, dist_err_after = 0, sat_err = 0;
  for (size_t i = 0; i < T.size(); ++i) {
    if (std::fabs(T[i] - 9.0f) < 0.0005f) yaw_err = std::fabs(wrap_pi(deg2rad(Y[i] - Ysp[i])));
    if (T[i] >= 9.0f && T[i] < 9.5f) dist_peak = std::fmax(dist_peak, std::fabs(R[i]));
    if (std::fabs(T[i] - 9.8f) < 0.0005f) dist_err_after = std::fabs(R[i]);
    if (std::fabs(T[i] - 11.5f) < 0.0005f) sat_err = std::fabs(R[i] - 35.0f);
  }
  expect(rad2deg(yaw_err) < 2.0f, "yaw 90deg ramp: error 1 s after [deg]", rad2deg(yaw_err), "< 2");
  expect(dist_peak < 10.0f, "0.25 Nm x 50 ms gust: peak roll [deg]", dist_peak, "< 10");
  expect(dist_err_after < 0.5f, "gust: roll 0.8 s later [deg]", dist_err_after, "< 0.5");
  expect(sat_err < 1.0f, "35deg step @ 85% throttle: err @1 s [deg]", sat_err, "< 1");
  std::printf("  (mixer saturated on %d of %zu cycles)\n", max_loop_sat, T.size());
}

// Estimator alone, from a wrong initial attitude with uncorrected gyro bias.
void run_estimator(const std::string& out_dir) {
  std::printf("\n== estimator convergence (wrong initial attitude + gyro bias) ==\n");
  const float dt = 0.001f;
  const float t_end = 15.0f;
  ImuModel imu;
  imu.gyro_bias = {deg2rad(1.5f), deg2rad(-1.0f), 0.0f};  // uncalibrated residual bias

  MahonyParams mp;
  mp.kp = 1.0f;
  mp.ki = 0.5f;  // s^2 + kp s + ki: poles -0.5 +/- 0.5j, ~2 s bias time constant
  MahonyFilter mahony(mp);
  MahonyParams mp_hi = mp;
  mp_hi.kp = 5.0f;
  MahonyFilter mahony_fast(mp_hi);
  ComplementaryParams cp;
  cp.tau = 0.5f;
  ComplementaryFilter comp(cp);
  for (AttitudeEstimator* e : {static_cast<AttitudeEstimator*>(&mahony),
                               static_cast<AttitudeEstimator*>(&mahony_fast),
                               static_cast<AttitudeEstimator*>(&comp)}) {
    e->reset(Quat::identity());
  }

  FILE* f = std::fopen((out_dir + "/estimator.csv").c_str(), "w");
  if (!f) {
    ++g_failures;
    return;
  }
  std::fprintf(f, "t,roll,pitch,mahony_roll,mahony_pitch,mahony5_roll,mahony5_pitch,"
                  "comp_roll,comp_pitch,err_mahony,err_mahony5,err_comp\n");

  float err_m_end = 0, err_c_end = 0, err_m_1s = 0;
  for (int k = 1; static_cast<float>(k) * dt <= t_end; ++k) {
    const float t = static_cast<float>(k) * dt;
    // truth sways around roll 30, pitch -20
    const float roll = deg2rad(30.0f + 10.0f * std::sin(0.8f * t));
    const float pitch = deg2rad(-20.0f + 8.0f * std::sin(0.5f * t + 1.0f));
    const float droll = deg2rad(8.0f * std::cos(0.8f * t));
    const float dpitch = deg2rad(4.0f * std::cos(0.5f * t + 1.0f));
    const Quat q = Quat::from_euler(roll, pitch, 0.0f);
    // body rates for these Euler rates with yaw rate = 0
    const Vec3 w{droll, std::cos(roll) * dpitch, -std::sin(roll) * dpitch};
    const ImuSample s = imu.sample(q, w, static_cast<uint64_t>(k) * 1000u);
    mahony.update(s.gyro, s.accel, dt);
    mahony_fast.update(s.gyro, s.accel, dt);
    comp.update(s.gyro, s.accel, dt);

    auto tilt_err = [&](const Quat& e) {
      const Vec3 a = e.rotate_inverse({0, 0, 1}), b = q.rotate_inverse({0, 0, 1});
      return rad2deg(std::acos(clamp(a.dot(b), -1.0f, 1.0f)));
    };
    const Vec3 em = mahony.attitude().to_euler(), em5 = mahony_fast.attitude().to_euler(),
               ec = comp.attitude().to_euler();
    const float e1 = tilt_err(mahony.attitude()), e2 = tilt_err(mahony_fast.attitude()),
                e3 = tilt_err(comp.attitude());
    std::fprintf(f, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f\n",
                 static_cast<double>(t), static_cast<double>(rad2deg(roll)),
                 static_cast<double>(rad2deg(pitch)), static_cast<double>(rad2deg(em.x)),
                 static_cast<double>(rad2deg(em.y)), static_cast<double>(rad2deg(em5.x)),
                 static_cast<double>(rad2deg(em5.y)), static_cast<double>(rad2deg(ec.x)),
                 static_cast<double>(rad2deg(ec.y)), static_cast<double>(e1),
                 static_cast<double>(e2), static_cast<double>(e3));
    if (k == 1000) err_m_1s = e1;
    if (t > t_end - 1.0f) {
      err_m_end = std::fmax(err_m_end, e1);
      err_c_end = std::fmax(err_c_end, e3);
    }
  }
  std::fclose(f);
  expect(err_m_1s < 18.0f, "mahony kp=1: tilt err after 1 s [deg]", err_m_1s, "< 18 (from 36)");
  expect(err_m_end < 0.5f, "mahony kp=1: max tilt err, last 1 s [deg]", err_m_end, "< 0.5");
  expect(err_c_end < 3.0f, "complementary: max tilt err, last 1 s [deg]", err_c_end, "< 3");
  std::printf("  bias estimate (deg/s): %.2f %.2f (true 1.50 -1.00; only the part normal to\n"
              "  gravity is observable while tilted, so the axes mix through the sway)\n",
              static_cast<double>(rad2deg(mahony.gyro_bias().x)),
              static_cast<double>(rad2deg(mahony.gyro_bias().y)));
}

// One axis, actuator too weak for the step, with and without anti-windup.
void run_antiwindup(const std::string& out_dir) {
  std::printf("\n== anti-windup (single axis, weak actuator, 60 deg step) ==\n");
  const float dt = 0.001f;
  const float J = 0.0045f, gain = 2.83f;  // torque per normalised command
  const float u_max = 0.04f;              // weak actuator: saturates hard

  struct Loop {
    Pid pid;
    float th = 0, w = 0, peak = 0;
  };
  PidGains g = AttitudeControllerConfig{}.rate[0];
  g.out_limit = u_max;
  g.i_limit = u_max;
  Loop aw{Pid(g)};
  g.anti_windup = false;
  Loop naive{Pid(g)};
  const float kp_angle = 8.0f, max_rate = deg2rad(220.0f);
  const float target = deg2rad(60.0f);
  // constant disturbance, so the integrator has real work to do
  const float dist = 0.02f;

  FILE* f = std::fopen((out_dir + "/antiwindup.csv").c_str(), "w");
  if (!f) {
    ++g_failures;
    return;
  }
  std::fprintf(f, "t,setpoint,angle_aw,angle_naive,i_aw,i_naive\n");
  for (int k = 1; k <= 4000; ++k) {
    const float t = static_cast<float>(k) * dt;
    const float sp = t >= 0.5f ? target : 0.0f;
    for (Loop* l : {&aw, &naive}) {
      const float rate_sp = clamp(kp_angle * (sp - l->th), -max_rate, max_rate);
      const float u = l->pid.update(rate_sp, l->w, dt);
      l->w += (gain * u - dist) / J * dt;
      l->th += l->w * dt;
      if (t >= 0.5f) l->peak = std::fmax(l->peak, l->th);
    }
    std::fprintf(f, "%.3f,%.3f,%.4f,%.4f,%.5f,%.5f\n", static_cast<double>(t),
                 static_cast<double>(rad2deg(sp)), static_cast<double>(rad2deg(aw.th)),
                 static_cast<double>(rad2deg(naive.th)),
                 static_cast<double>(aw.pid.integrator()),
                 static_cast<double>(naive.pid.integrator()));
  }
  std::fclose(f);
  const float os_aw = (aw.peak / target - 1.0f) * 100.0f;
  const float os_naive = (naive.peak / target - 1.0f) * 100.0f;
  expect(os_aw < 5.0f, "with anti-windup: overshoot [%]", os_aw, "< 5");
  expect(os_naive > os_aw + 5.0f, "without anti-windup: overshoot [%]", os_naive, "> aw + 5");
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out_dir = argc > 1 ? argv[1] : "sim_out";
  std::string mk = "mkdir -p '" + out_dir + "'";
  if (std::system(mk.c_str()) != 0) {
    std::fprintf(stderr, "cannot create %s\n", out_dir.c_str());
    return 2;
  }
  g_metrics = std::fopen((out_dir + "/metrics.csv").c_str(), "w");
  if (g_metrics) std::fprintf(g_metrics, "result,metric,value,limit\n");

  run_closed_loop(out_dir);
  run_estimator(out_dir);
  run_antiwindup(out_dir);

  if (g_metrics) std::fclose(g_metrics);
  std::printf("\nsim: %s (%d metric failures). CSV in %s\n", g_failures ? "FAIL" : "PASS",
              g_failures, out_dir.c_str());
  return g_failures ? 1 : 0;
}
