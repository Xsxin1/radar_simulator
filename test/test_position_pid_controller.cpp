#include <cmath>

#include <gtest/gtest.h>

#include <class_simulator/position_pid_controller.hpp>

namespace class_simulator
{
namespace
{

TEST(PositionPidController, UsesPositionErrorAndClampsEffort)
{
  PositionPidConfig config;
  config.p_gain = 4.0;
  config.max_effort = 2.0;

  PositionPidController controller(config);

  EXPECT_DOUBLE_EQ(controller.Update(1.0, 0.0, 0.01), 2.0);
  EXPECT_DOUBLE_EQ(controller.Update(-1.0, 0.0, 0.01), -2.0);
}

TEST(PositionPidController, AccumulatesIntegralWithinLimit)
{
  PositionPidConfig config;
  config.p_gain = 0.0;
  config.i_gain = 10.0;
  config.d_gain = 0.0;
  config.max_effort = 100.0;
  config.integral_limit = 0.2;
  config.max_dt = 1.0;

  PositionPidController controller(config);

  EXPECT_NEAR(controller.Update(1.0, 0.0, 0.05), 0.5, 1e-9);
  EXPECT_NEAR(controller.Update(1.0, 0.0, 0.20), 2.0, 1e-9);
  EXPECT_NEAR(controller.Update(1.0, 0.0, 0.20), 2.0, 1e-9);
}

TEST(PositionPidController, UsesErrorDerivativeAfterFirstSample)
{
  PositionPidConfig config;
  config.p_gain = 0.0;
  config.i_gain = 0.0;
  config.d_gain = 0.5;
  config.max_effort = 100.0;
  config.max_dt = 1.0;

  PositionPidController controller(config);

  EXPECT_DOUBLE_EQ(controller.Update(1.0, 0.0, 0.1), 0.0);
  EXPECT_NEAR(controller.Update(1.0, 0.5, 0.1), -2.5, 1e-9);
}

TEST(PositionPidController, IgnoresInvalidDtForIntegralAndDerivative)
{
  PositionPidConfig config;
  config.p_gain = 2.0;
  config.i_gain = 10.0;
  config.d_gain = 10.0;
  config.max_effort = 100.0;

  PositionPidController controller(config);

  EXPECT_DOUBLE_EQ(controller.Update(1.0, 0.25, 0.0), 1.5);
  EXPECT_DOUBLE_EQ(controller.Update(1.0, 0.25, NAN), 1.5);
}

} // namespace
} // namespace class_simulator
