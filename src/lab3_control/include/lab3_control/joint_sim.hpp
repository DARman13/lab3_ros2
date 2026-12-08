#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <utility>
#include <vector>

// Параметри симуляції приводу суглоба з П-регулятором
struct SimParams {
  double kp = 5.0;               // пропорційний коефіцієнт
  double period = 0.05;          // період квантування регулятора T = 50 мс
  double a_max = 0.5;            // обмеження прискорення/гальмування, рад/с^2
  double x_target = 0.05;        // цільове положення, рад
  double actuation_delay = 0.0;  // затримка актуації, с
  double feedback_delay = 0.0;   // затримка зворотного зв'язку, с
  bool compensate = false;       // лінійний предиктор за швидкістю
  double dt = 0.001;             // крок інтегрування фізики 1 мс
};

struct Sample { double t, x, v, u; };

struct Metrics {
  double x_max = 0.0;           // максимальне положення, рад
  double overshoot_pct = 0.0;   // перерегулювання, %
  double settling_time = 0.0;   // час встановлення (±2 %), с (-1: не встановилось)
  double tail_amplitude = 0.0;  // розмах x на останній чверті інтервалу
  bool limit_cycle = false;     // ознака незатухаючих автоколивань
};

class JointDelaySimulator {
public:
  explicit JointDelaySimulator(const SimParams &p) : p_(p) {
    fb_steps_ = static_cast<size_t>(std::llround(p_.feedback_delay / p_.dt));
    fb_history_.assign(fb_steps_ + 1, {0.0, 0.0});
  }

  // Один крок фізики: застосування команд, що "дозріли", обмеження прискорення, інтегрування
  void step_physics(double t) {
    while (!cmd_queue_.empty() && cmd_queue_.front().first <= t + 1e-9) {
      active_u_ = cmd_queue_.front().second;
      cmd_queue_.pop_front();
    }
    const double max_dv = p_.a_max * p_.dt;
    v_ += std::clamp(active_u_ - v_, -max_dv, max_dv);
    x_ += v_ * p_.dt;

    fb_history_.push_back({x_, v_});
    if (fb_history_.size() > fb_steps_ + 1) fb_history_.pop_front();
  }

  // Вимірювання, яке бачить регулятор (стан енкодера feedback_delay тому)
  std::pair<double, double> measured() const { return fb_history_.front(); }

  // Постановка команди у чергу актуації (набуде чинності через actuation_delay)
  void push_command(double t, double u) { cmd_queue_.push_back({t + p_.actuation_delay, u}); }

  // П-регулятор: u = Kp * e, e = x_target - x_pred
  double compute_control(double t) {
    const auto [x_meas, v_meas] = measured();
    const double dt_loop = p_.actuation_delay + p_.feedback_delay;
    const double x_eval = p_.compensate ? (x_meas + v_meas * dt_loop) : x_meas;
    const double u = p_.kp * (p_.x_target - x_eval);
    push_command(t, u);
    return u;
  }

  double x() const { return x_; }
  double v() const { return v_; }

private:
  SimParams p_;
  size_t fb_steps_ = 0;
  double x_ = 0.0, v_ = 0.0, active_u_ = 0.0;
  std::deque<std::pair<double, double>> fb_history_;
  std::deque<std::pair<double, double>> cmd_queue_;
};

// Повний прогін симуляції на інтервалі duration (с); запис кожні 10 мс
inline std::vector<Sample> run_simulation(const SimParams &p, double duration) {
  JointDelaySimulator sim(p);
  std::vector<Sample> trace;
  const long long total = std::llround(duration / p.dt);
  const long long ctrl_every = std::max(1LL, std::llround(p.period / p.dt));
  double u = 0.0;
  for (long long k = 0; k < total; ++k) {
    const double t = k * p.dt;
    if (k % ctrl_every == 0) u = sim.compute_control(t);
    sim.step_physics(t);
    if (k % 10 == 0) trace.push_back({t + p.dt, sim.x(), sim.v(), u});
  }
  return trace;
}

inline Metrics compute_metrics(const std::vector<Sample> &tr, const SimParams &p) {
  Metrics m;
  if (tr.empty()) return m;
  const double tgt = p.x_target;
  for (const auto &s : tr) m.x_max = std::max(m.x_max, s.x);
  m.overshoot_pct = std::max(0.0, (m.x_max - tgt) / tgt * 100.0);

  // Час встановлення: остання мить, коли |x - target| > 2 % від цілі
  const double band = 0.02 * tgt;
  m.settling_time = 0.0;
  for (const auto &s : tr)
    if (std::fabs(s.x - tgt) > band) m.settling_time = s.t;
  if (std::fabs(tr.back().x - tgt) > band) m.settling_time = -1.0;

  // Автоколивання: розмах x на останній чверті інтервалу не затухає
  const double t_end = tr.back().t;
  double lo = 1e9, hi = -1e9;
  for (const auto &s : tr)
    if (s.t >= 0.75 * t_end) { lo = std::min(lo, s.x - tgt); hi = std::max(hi, s.x - tgt); }
  m.tail_amplitude = hi - lo;
  m.limit_cycle = m.tail_amplitude > 2.0 * band;
  return m;
}
