#ifndef CLASS_SIMULATOR_POSITION_PID_CONTROLLER_HPP_
#define CLASS_SIMULATOR_POSITION_PID_CONTROLLER_HPP_

#include <algorithm>
#include <cmath>

namespace class_simulator
{

struct PositionPidConfig
{
  double p_gain{8.0};
  double i_gain{0.0};
  double d_gain{0.15};
  double max_effort{20.0};
  double integral_limit{0.1};
  double max_dt{0.02};
};

class PositionPidController
{
  public:
  explicit PositionPidController(PositionPidConfig config = PositionPidConfig())
  {
    SetConfig(config);
  }

  void SetConfig(PositionPidConfig config)
  {
    config_ = Normalize(config);
    integral_error_ =
        Clamp(integral_error_, -config_.integral_limit, config_.integral_limit);
  }

  void Reset()
  {
    integral_error_ = 0.0;
    previous_error_ = 0.0;
    has_previous_error_ = false;
  }

  double Update(double target, double current, double dt)
  {
    const double error = target - current;
    const double effective_dt = GetEffectiveDt(dt);

    double derivative_error = 0.0;
    if (effective_dt > 0.0)
    {
      integral_error_ =
          Clamp(integral_error_ + error * effective_dt,
                -config_.integral_limit, config_.integral_limit);
      if (has_previous_error_)
      {
        derivative_error = (error - previous_error_) / effective_dt;
      }
      previous_error_ = error;
      has_previous_error_ = true;
    }

    const double effort = config_.p_gain * error +
                          config_.i_gain * integral_error_ +
                          config_.d_gain * derivative_error;
    return Clamp(effort, -config_.max_effort, config_.max_effort);
  }

  private:
  static double Clamp(double value, double low, double high)
  {
    return std::max(low, std::min(value, high));
  }

  static double FiniteOr(double value, double fallback)
  {
    return std::isfinite(value) ? value : fallback;
  }

  static PositionPidConfig Normalize(PositionPidConfig config)
  {
    const PositionPidConfig defaults;
    config.p_gain = FiniteOr(config.p_gain, defaults.p_gain);
    config.i_gain = FiniteOr(config.i_gain, defaults.i_gain);
    config.d_gain = FiniteOr(config.d_gain, defaults.d_gain);
    config.max_effort = std::abs(FiniteOr(config.max_effort,
                                          defaults.max_effort));
    config.integral_limit = std::abs(FiniteOr(config.integral_limit,
                                              defaults.integral_limit));
    config.max_dt = FiniteOr(config.max_dt, defaults.max_dt);
    if (config.max_dt <= 0.0)
    {
      config.max_dt = defaults.max_dt;
    }
    return config;
  }

  double GetEffectiveDt(double dt) const
  {
    if (!std::isfinite(dt) || dt <= 0.0)
    {
      return 0.0;
    }
    return std::min(dt, config_.max_dt);
  }

  PositionPidConfig config_;
  double integral_error_{0.0};
  double previous_error_{0.0};
  bool has_previous_error_{false};
};

} // namespace class_simulator

#endif // CLASS_SIMULATOR_POSITION_PID_CONTROLLER_HPP_
