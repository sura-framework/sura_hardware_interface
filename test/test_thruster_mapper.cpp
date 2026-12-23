#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "sura_hardware_interface/thrusters/thruster_mapper.hpp"

using sura_hardware_interface::ThrusterMapper;

class ThrusterMapperTest : public ::testing::TestWithParam<std::string>
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(mapper.loadCsv(std::string(CONFIG_DIR) + "/" + GetParam()));
  }

  ThrusterMapper mapper;
};

TEST_P(ThrusterMapperTest, ZeroForceIsNeutral)
{
  EXPECT_NEAR(mapper.forceToPwm(0.0), 1500.0, 40.0);
  EXPECT_NEAR(mapper.forceToStonefish(0.0), 0.0, 0.05);
}

TEST_P(ThrusterMapperTest, NotANumberIsTheSameAsZeroForce)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(mapper.forceToPwm(nan), mapper.forceToPwm(0.0));
  EXPECT_DOUBLE_EQ(mapper.forceToStonefish(nan), mapper.forceToStonefish(0.0));
}

TEST_P(ThrusterMapperTest, HugeForcesStayInsideTheTable)
{
  for (const double force : {-1e9, 1e9, -std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_GE(mapper.forceToPwm(force), 1000.0);
    EXPECT_LE(mapper.forceToPwm(force), 2000.0);
  }
}

TEST_P(ThrusterMapperTest, MoreForceNeverMeansLessPwm)
{
  double previous = mapper.forceToPwm(-200.0);
  for (double force = -200.0; force <= 200.0; force += 0.05) {
    const double pwm = mapper.forceToPwm(force);
    // The tables have several PWM values without force, and any of them is valid there.
    const bool neutral = std::abs(force) < 0.05;
    ASSERT_TRUE(pwm >= previous - 1e-9 || neutral) << "force " << force;
    previous = pwm;
  }
}

INSTANTIATE_TEST_SUITE_P(
  Tables, ThrusterMapperTest,
  ::testing::Values("a50_lookup.csv", "m200_lookup.csv", "t200_lookup.csv", "t500_lookup.csv"),
  [](const auto & info) {return info.param.substr(0, info.param.find('_'));});
