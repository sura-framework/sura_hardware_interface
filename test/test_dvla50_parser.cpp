#include <gtest/gtest.h>

#include <string>

#include "../src/sensors/dvla50_interface.cpp"

namespace sura_hardware_interface
{

// Report with the format of the Water Linked documentation.
const std::string kReport =
  R"({"time":106.3935775756836,"vx":-3.713480691658333e-05,"vy":5.703703573090024e-05,)"
  R"("vz":2.4990416932269e-05,"fom":0.00016016385052353144,"covariance":[[1e-9,2],[3,4]],)"
  R"("altitude":0.4949,"transducers":[{"id":0,"velocity":0.0001,"distance":0.5,"rssi":-30.4,)"
  R"("nsd":-88.7,"beam_valid":true}],"velocity_valid":true,"status":0,"format":"json_v3.1",)"
  R"("type":"velocity","time_of_validity":1638191471563017})";

TEST(DvlA50Parser, ReadsTheVelocityReport)
{
  double value = 0.0;
  ASSERT_TRUE(json_double(kReport, "vx", value));
  EXPECT_DOUBLE_EQ(value, -3.713480691658333e-05);
  ASSERT_TRUE(json_double(kReport, "altitude", value));
  EXPECT_DOUBLE_EQ(value, 0.4949);
  ASSERT_TRUE(json_double(kReport, "fom", value));
  EXPECT_DOUBLE_EQ(value, 0.00016016385052353144);

  bool valid = false;
  ASSERT_TRUE(json_bool(kReport, "velocity_valid", valid));
  EXPECT_TRUE(valid);
  EXPECT_TRUE(is_velocity_report(kReport));
}

TEST(DvlA50Parser, AcceptsSpaces)
{
  double value = 0.0;
  ASSERT_TRUE(json_double(R"({ "vx" : -1.5 , "vy": 2 })", "vx", value));
  EXPECT_DOUBLE_EQ(value, -1.5);
  EXPECT_TRUE(is_velocity_report(R"({ "type" : "velocity" })"));
}

TEST(DvlA50Parser, RejectsMissingAndBrokenValues)
{
  double value = 7.0;
  EXPECT_FALSE(json_double(kReport, "missing", value));
  EXPECT_FALSE(json_double(R"({"altitude":null})", "altitude", value));
  EXPECT_FALSE(json_double(R"({"altitude":)", "altitude", value));
  EXPECT_FALSE(json_double("", "altitude", value));
  EXPECT_DOUBLE_EQ(value, 7.0);

  bool valid = false;
  EXPECT_FALSE(json_bool(R"({"velocity_valid":3})", "velocity_valid", valid));
  EXPECT_FALSE(is_velocity_report(R"({"type":"position_local"})"));
}

}  // namespace sura_hardware_interface
