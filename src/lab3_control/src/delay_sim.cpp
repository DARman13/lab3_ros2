// Вузол симуляції П-регулятора приводу суглоба із затримками актуації та фідбеку.
#include <cstdio>
#include <string>
#include <vector>

#include "lab3_control/joint_sim.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

void save_csv(const std::string &path, const std::vector<Sample> &tr) {
  FILE *f = std::fopen(path.c_str(), "w");
  if (!f) return;
  std::fprintf(f, "t,x,v,u\n");
  for (const auto &s : tr) std::fprintf(f, "%.4f,%.6f,%.6f,%.6f\n", s.t, s.x, s.v, s.u);
  std::fclose(f);
}

}  // namespace

class DelaySimNode : public rclcpp::Node {
public:
  DelaySimNode() : Node("delay_sim") {
    p_.kp = declare_parameter<double>("kp", 5.0);
    p_.period = declare_parameter<double>("period", 0.05);
    p_.a_max = declare_parameter<double>("a_max", 0.5);
    p_.x_target = declare_parameter<double>("x_target", 0.05);
    p_.actuation_delay = declare_parameter<double>("actuation_delay", 0.0);
    p_.feedback_delay = declare_parameter<double>("feedback_delay", 0.0);
    p_.compensate = declare_parameter<bool>("compensate", false);
    duration_ = declare_parameter<double>("duration", 10.0);
    output_csv_ = declare_parameter<std::string>("output_csv", "result.csv");
    sweep_ = declare_parameter<bool>("sweep", false);
  }

  void run() { sweep_ ? run_sweep() : run_single(); }

private:
  void run_single() {
    const auto tr = run_simulation(p_, duration_);
    const auto m = compute_metrics(tr, p_);
    save_csv(output_csv_, tr);
    RCLCPP_INFO(get_logger(),
                "Kp=%.1f T=%.0f мс Δt_act=%.0f мс Δt_fb=%.0f мс Δt_loop=%.0f мс предиктор=%s",
                p_.kp, p_.period * 1e3, p_.actuation_delay * 1e3, p_.feedback_delay * 1e3,
                (p_.actuation_delay + p_.feedback_delay) * 1e3, p_.compensate ? "так" : "ні");
    RCLCPP_INFO(get_logger(),
                "x_max=%.4f рад | перерегулювання=%.1f %% | час встановлення (±2%%)=%s | "
                "автоколивання=%s",
                m.x_max, m.overshoot_pct,
                m.settling_time < 0 ? "не встановилось" : (std::to_string(m.settling_time) + " с").c_str(),
                m.limit_cycle ? "ТАК" : "ні");
    RCLCPP_INFO(get_logger(), "Траєкторію збережено у %s (%zu точок)", output_csv_.c_str(), tr.size());
  }

  // Параметричне дослідження: Kp x T x Δt_loop (затримка ділиться 2:1 між актуацією і фідбеком)
  void run_sweep() {
    const double kps[] = {2.0, 5.0, 10.0};
    const double periods[] = {0.05, 0.10};
    const double loops[] = {0.0, 0.10, 0.15, 0.20, 0.30};
    FILE *f = std::fopen(output_csv_.c_str(), "w");
    if (!f) {
      RCLCPP_ERROR(get_logger(), "Не вдалося відкрити %s", output_csv_.c_str());
      return;
    }
    std::fprintf(f, "kp,T_ms,dt_loop_ms,x_max,overshoot_pct,settling_s,tail_amp,limit_cycle\n");
    int n = 0;
    for (double kp : kps)
      for (double T : periods)
        for (double dl : loops) {
          SimParams p = p_;
          p.kp = kp;
          p.period = T;
          p.actuation_delay = dl * 2.0 / 3.0;
          p.feedback_delay = dl / 3.0;
          const auto m = compute_metrics(run_simulation(p, 20.0), p);
          std::fprintf(f, "%.0f,%.0f,%.0f,%.4f,%.1f,%.2f,%.4f,%d\n", kp, T * 1e3, dl * 1e3, m.x_max,
                       m.overshoot_pct, m.settling_time, m.tail_amplitude, m.limit_cycle ? 1 : 0);
          RCLCPP_INFO(get_logger(),
                      "[%2d] Kp=%4.1f T=%3.0f мс Δt_loop=%3.0f мс -> перерегулювання=%7.1f %%, %s",
                      ++n, kp, T * 1e3, dl * 1e3, m.overshoot_pct,
                      m.limit_cycle ? "автоколивання" : "затухає");
        }
    std::fclose(f);
    RCLCPP_INFO(get_logger(), "Виконано %d комбінацій, результати у %s", n, output_csv_.c_str());
  }

  SimParams p_;
  double duration_ = 10.0;
  std::string output_csv_;
  bool sweep_ = false;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DelaySimNode>();
  node->run();
  rclcpp::shutdown();
  return 0;
}
