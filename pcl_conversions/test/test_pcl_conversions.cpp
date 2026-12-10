#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "pcl_conversions/pcl_conversions.h"

namespace {

class PCLConversionTests : public ::testing::Test {
protected:
  virtual void SetUp() {
    pcl_image.header.stamp = 3141592653;
    pcl_image.header.frame_id = "pcl";
    pcl_image.height = 1;
    pcl_image.width = 2;
    pcl_image.step = 1;
    pcl_image.is_bigendian = true;
    pcl_image.encoding = "bgr8";
    pcl_image.data.resize(2);
    pcl_image.data[0] = 0x42;
    pcl_image.data[1] = 0x43;

    pcl_pc2.header.stamp = 3141592653;
    pcl_pc2.header.frame_id = "pcl";
    pcl_pc2.height = 1;
    pcl_pc2.width = 2;
    pcl_pc2.point_step = 1;
    pcl_pc2.row_step = 1;
    pcl_pc2.is_bigendian = true;
    pcl_pc2.is_dense = true;
    pcl_pc2.fields.resize(2);
    pcl_pc2.fields[1].name = "XYZ";
    pcl_pc2.fields[1].datatype = pcl::PCLPointField::INT8;
    pcl_pc2.fields[1].count = 3;
    pcl_pc2.fields[1].offset = 0;
    pcl_pc2.fields[0].name = "RGB";
    pcl_pc2.fields[0].datatype = pcl::PCLPointField::INT8;
    pcl_pc2.fields[0].count = 3;
    pcl_pc2.fields[0].offset = 8 * 3;
    pcl_pc2.data.resize(2);
    pcl_pc2.data[0] = 0x42;
    pcl_pc2.data[1] = 0x43;
  }

  pcl::PCLImage pcl_image;
  sensor_msgs::msg::Image image;

  pcl::PCLPointCloud2 pcl_pc2;
  sensor_msgs::msg::PointCloud2 pc2;
};

template<class T>
void test_image(T &image) {
  EXPECT_EQ(std::string("pcl"), image.header.frame_id);
  EXPECT_EQ(1U, image.height);
  EXPECT_EQ(2U, image.width);
  EXPECT_EQ(1U, image.step);
  EXPECT_TRUE(image.is_bigendian);
  EXPECT_EQ(std::string("bgr8"), image.encoding);
  EXPECT_EQ(2U, image.data.size());
  EXPECT_EQ(0x42, image.data[0]);
  EXPECT_EQ(0x43, image.data[1]);
}

TEST_F(PCLConversionTests, imageConversion) {
  pcl_conversions::fromPCL(pcl_image, image);
  test_image(image);
  pcl::PCLImage pcl_image2;
  pcl_conversions::toPCL(image, pcl_image2);
  test_image(pcl_image2);
  EXPECT_EQ(pcl_image.header.stamp, pcl_image2.header.stamp);
}

template<class T>
void test_pc(T &pc) {
  EXPECT_EQ(std::string("pcl"), pc.header.frame_id);
  EXPECT_EQ(1U, pc.height);
  EXPECT_EQ(2U, pc.width);
  EXPECT_EQ(1U, pc.point_step);
  EXPECT_EQ(1U, pc.row_step);
  EXPECT_TRUE(pc.is_bigendian);
  EXPECT_TRUE(pc.is_dense);
  EXPECT_EQ("XYZ", pc.fields[0].name);
  EXPECT_EQ(pcl::PCLPointField::INT8, pc.fields[0].datatype);
  EXPECT_EQ(3U, pc.fields[0].count);
  EXPECT_EQ(0U, pc.fields[0].offset);
  EXPECT_EQ("RGB", pc.fields[1].name);
  EXPECT_EQ(pcl::PCLPointField::INT8, pc.fields[1].datatype);
  EXPECT_EQ(3U, pc.fields[1].count);
  EXPECT_EQ(8U * 3U, pc.fields[1].offset);
  EXPECT_EQ(2U, pc.data.size());
  EXPECT_EQ(0x42, pc.data[0]);
  EXPECT_EQ(0x43, pc.data[1]);
}

TEST_F(PCLConversionTests, pointcloud2Conversion) {
  pcl_conversions::fromPCL(pcl_pc2, pc2);
  test_pc(pc2);
  pcl::PCLPointCloud2 pcl_pc2_2;
  pcl_conversions::toPCL(pc2, pcl_pc2_2);
  test_pc(pcl_pc2_2);
  EXPECT_EQ(pcl_pc2.header.stamp, pcl_pc2_2.header.stamp);
}

} // namespace


struct StampTestData
{
  const rclcpp::Time stamp_;
  rclcpp::Time stamp2_;

  explicit StampTestData(const rclcpp::Time &stamp)
    : stamp_(stamp)
  {
    std::uint64_t pcl_stamp;
    pcl_conversions::toPCL(stamp_, pcl_stamp);
    pcl_conversions::fromPCL(pcl_stamp, stamp2_);
  }
};

TEST(PCLConversionStamp, Stamps)
{
  {
    const StampTestData d(rclcpp::Time(1, 1000));
    EXPECT_TRUE(d.stamp_==d.stamp2_);
  }

  {
    const StampTestData d(rclcpp::Time(1, 999999000));
    EXPECT_TRUE(d.stamp_==d.stamp2_);
  }

  {
    const StampTestData d(rclcpp::Time(1, 999000000));
    EXPECT_TRUE(d.stamp_==d.stamp2_);
  }

  {
    const StampTestData d(rclcpp::Time(1423680574, 746000000));
    EXPECT_TRUE(d.stamp_==d.stamp2_);
  }

  {
    const StampTestData d(rclcpp::Time(1423680629, 901000000));
    EXPECT_TRUE(d.stamp_==d.stamp2_);
  }
}

TEST(PCLConversionStamp, ToPclNanosecondStampsRounding)
{
  // <500ns rounding down is 0us
  {
    const rclcpp::Time d(rclcpp::Time(1000000000, 999999499));
    std::uint64_t pcl_stamp;
    pcl_conversions::toPCL(d, pcl_stamp);
    EXPECT_EQ(pcl_stamp, 1000000000999999);
  }

  // =500ns rounding down is 1us
  {
    const rclcpp::Time d(rclcpp::Time(1000000000, 999999500));
    std::uint64_t pcl_stamp;
    pcl_conversions::toPCL(d, pcl_stamp);
    EXPECT_EQ(pcl_stamp, 1000000001000000);

  }

  // >500ns rounding up is 1us
  {
    const rclcpp::Time d(rclcpp::Time(1000000000, 999999999));
    std::uint64_t pcl_stamp;
    pcl_conversions::toPCL(d, pcl_stamp);
    EXPECT_EQ(pcl_stamp, 1000000001000000);
  }
}

TEST(PCLConversionStamp, FromPCLPreservesClockType)
{
  {
    rclcpp::Time d;
    std::uint64_t pcl_stamp = 3768435;
    pcl_conversions::fromPCL(pcl_stamp, d);
    EXPECT_TRUE(d.get_clock_type() == RCL_SYSTEM_TIME);
  }
  {
    rclcpp::Time d{0, 0, RCL_ROS_TIME};
    std::uint64_t pcl_stamp = 3768435;
    pcl_conversions::fromPCL(pcl_stamp, d);
    EXPECT_TRUE(d.get_clock_type() == RCL_ROS_TIME);
  }
  {
    rclcpp::Time d{0, 0, RCL_STEADY_TIME};
    std::uint64_t pcl_stamp = 3768435;
    pcl_conversions::fromPCL(pcl_stamp, d);
    EXPECT_TRUE(d.get_clock_type() == RCL_STEADY_TIME);
  }
  {
    rclcpp::Time d{0, 0, RCL_CLOCK_UNINITIALIZED};
    std::uint64_t pcl_stamp = 3768435;
    pcl_conversions::fromPCL(pcl_stamp, d);
    EXPECT_TRUE(d.get_clock_type() == RCL_CLOCK_UNINITIALIZED);
  }
}

namespace {

// Make a cloud with FLOAT32 fields x, y and z at the given offsets
sensor_msgs::msg::PointCloud2 makeXYZCloud(
  const std::vector<std::array<float, 3>> & points, std::uint32_t point_step,
  const std::array<std::uint32_t, 3> & offsets)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.point_step = point_step;
  cloud.row_step = cloud.width * point_step;
  cloud.is_dense = true;
  const char * names[3] = {"x", "y", "z"};
  for (size_t f = 0; f < 3; ++f) {
    sensor_msgs::msg::PointField field;
    field.name = names[f];
    field.offset = offsets[f];
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.data.resize(points.size() * point_step);
  for (size_t p = 0; p < points.size(); ++p) {
    for (size_t f = 0; f < 3; ++f) {
      memcpy(&cloud.data[p * point_step + offsets[f]], &points[p][f], sizeof(float));
    }
  }
  return cloud;
}

// Read x, y and z of every point of a cloud made by makeXYZCloud or concatenatePointCloud
std::vector<std::array<float, 3>> readXYZ(const sensor_msgs::msg::PointCloud2 & cloud)
{
  std::vector<std::array<float, 3>> points(cloud.width * cloud.height);
  for (size_t p = 0; p < points.size(); ++p) {
    for (size_t f = 0; f < 3; ++f) {
      memcpy(&points[p][f], &cloud.data[p * cloud.point_step + cloud.fields[f].offset],
        sizeof(float));
    }
  }
  return points;
}

const std::vector<std::array<float, 3>> points1 = {{1.f, 2.f, 3.f}, {4.f, 5.f, 6.f}};
const std::vector<std::array<float, 3>> points2 = {{7.f, 8.f, 9.f}, {10.f, 11.f, 12.f}};
const std::vector<std::array<float, 3>> points12 = {
  {1.f, 2.f, 3.f}, {4.f, 5.f, 6.f}, {7.f, 8.f, 9.f}, {10.f, 11.f, 12.f}};

}  // namespace

TEST(PCLConcatenatePointCloud, SameLayout)
{
  const auto cloud1 = makeXYZCloud(points1, 16, {0, 4, 8});
  const auto cloud2 = makeXYZCloud(points2, 16, {0, 4, 8});
  sensor_msgs::msg::PointCloud2 out;
  ASSERT_TRUE(pcl::concatenatePointCloud(cloud1, cloud2, out));
  EXPECT_EQ(out.width, 4u);
  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.point_step, 16u);
  EXPECT_EQ(out.row_step, 64u);
  ASSERT_EQ(out.data.size(), 64u);
  EXPECT_EQ(readXYZ(out), points12);
}

TEST(PCLConcatenatePointCloud, BothEmpty)
{
  const auto cloud1 = makeXYZCloud({}, 16, {0, 4, 8});
  const auto cloud2 = makeXYZCloud({}, 16, {0, 4, 8});
  sensor_msgs::msg::PointCloud2 out;
  ASSERT_TRUE(pcl::concatenatePointCloud(cloud1, cloud2, out));
  EXPECT_EQ(out.width, 0u);
  EXPECT_TRUE(out.data.empty());
}

TEST(PCLConcatenatePointCloud, DifferentPointStep)
{
  // x, y and z with the padding of pcl::PointXYZ, and packed as pcl::toROSMsg makes them
  const auto padded1 = makeXYZCloud(points1, 16, {0, 4, 8});
  const auto packed2 = makeXYZCloud(points2, 12, {0, 4, 8});
  sensor_msgs::msg::PointCloud2 out;
  ASSERT_TRUE(pcl::concatenatePointCloud(padded1, packed2, out));
  EXPECT_EQ(out.width, 4u);
  EXPECT_EQ(out.point_step, 16u);
  ASSERT_EQ(out.data.size(), 64u);
  EXPECT_EQ(readXYZ(out), points12);

  const auto packed1 = makeXYZCloud(points1, 12, {0, 4, 8});
  const auto padded2 = makeXYZCloud(points2, 16, {0, 4, 8});
  ASSERT_TRUE(pcl::concatenatePointCloud(packed1, padded2, out));
  EXPECT_EQ(out.width, 4u);
  EXPECT_EQ(out.point_step, 12u);
  ASSERT_EQ(out.data.size(), 48u);
  EXPECT_EQ(readXYZ(out), points12);
}

TEST(PCLConcatenatePointCloud, DifferentFieldOffsets)
{
  const auto cloud1 = makeXYZCloud(points1, 16, {0, 4, 8});
  const auto cloud2 = makeXYZCloud(points2, 16, {4, 8, 12});
  sensor_msgs::msg::PointCloud2 out;
  ASSERT_TRUE(pcl::concatenatePointCloud(cloud1, cloud2, out));
  EXPECT_EQ(out.width, 4u);
  ASSERT_EQ(out.data.size(), 64u);
  EXPECT_EQ(readXYZ(out), points12);
}

TEST(PCLConcatenatePointCloud, DifferentFieldSize)
{
  const auto cloud1 = makeXYZCloud(points1, 16, {0, 4, 8});
  auto cloud2 = makeXYZCloud(points2, 16, {0, 8, 12});
  cloud2.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT64;
  sensor_msgs::msg::PointCloud2 out;
  EXPECT_FALSE(pcl::concatenatePointCloud(cloud1, cloud2, out));
}

int main(int argc, char **argv) {
  try {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
  } catch (std::exception &e) {
    std::cerr << "Unhandled Exception: " << e.what() << std::endl;
  }
  return 1;
}
