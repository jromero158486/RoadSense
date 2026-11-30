#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "roadsense/io/image.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

namespace fs = std::filesystem;

class Image : public ::testing::Test {
 protected:
  void SetUp() override {
    cv::Mat gray(8, 12, CV_8UC1, cv::Scalar(7));
    std::vector<std::uint8_t> buf;
    ASSERT_TRUE(cv::imencode(".png", gray, buf));
    png_.assign(buf.begin(), buf.end());
    cv::Mat color(8, 12, CV_8UC3, cv::Scalar(1, 2, 3));
    ASSERT_TRUE(cv::imencode(".png", color, buf));
    color_png_.assign(buf.begin(), buf.end());
  }
  fs::path write(const std::string& name, const std::string& bytes) {
    test::write_file(dir_.path() / name, bytes);
    return dir_.path() / name;
  }
  test::TempDir dir_{"image"};
  std::string png_;
  std::string color_png_;
};

TEST_F(Image, ReadsAndChecksExpectation) {
  const auto img = read_image(write("g.png", png_), {12, 8, 1});
  ASSERT_TRUE(img.ok()) << img.error().describe();
  EXPECT_EQ(img->channels(), 1);
  EXPECT_EQ(img->at<std::uint8_t>(3, 4), 7);
  EXPECT_TRUE(read_image(write("c.png", color_png_), {12, 8, 3}).ok());

  const auto size = read_image(dir_.path() / "g.png", {13, 8, 1});
  ASSERT_FALSE(size.ok());
  EXPECT_EQ(size.error().code, ErrorCode::kInconsistent);
  EXPECT_EQ(read_image(dir_.path() / "g.png", {0, 0, 3}).error().code, ErrorCode::kInconsistent);
  EXPECT_EQ(read_image(dir_.path() / "c.png", {0, 0, 1}).error().code, ErrorCode::kInconsistent);
}

TEST_F(Image, EveryTruncationIsRejectedBeforeDecoding) {
  for (std::size_t cut = 0; cut < png_.size(); ++cut) {
    const auto r = read_image(write("cut.png", png_.substr(0, cut)));
    ASSERT_FALSE(r.ok()) << cut;
    EXPECT_TRUE(r.error().code == ErrorCode::kTruncated || r.error().code == ErrorCode::kParse)
        << cut << ": " << r.error().describe();
  }
}

TEST_F(Image, NotAPngAndBadHeader) {
  EXPECT_EQ(read_image(write("j.png", "\xFF\xD8\xFF\xE0 JFIF")).error().code, ErrorCode::kParse);
  EXPECT_EQ(read_image(dir_.path() / "missing.png").error().code, ErrorCode::kIo);
  std::string huge = png_;
  huge[16] = '\x7F';  // IHDR width high byte -> > 16384 px
  EXPECT_EQ(read_image(write("huge.png", huge)).error().code, ErrorCode::kOutOfRange);
}

TEST_F(Image, CorruptedPixelDataFailsToDecode) {
  std::string bad = png_;
  const std::size_t idat = bad.find("IDAT");
  ASSERT_NE(idat, std::string::npos);
  for (std::size_t i = idat + 4; i < idat + 12 && i < bad.size(); ++i) {
    bad[i] = static_cast<char>(~bad[i]);
  }
  const auto r = read_image(write("bad.png", bad));
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().code, ErrorCode::kParse);
}

TEST(ImageFixture, SyncImagesHaveRectifiedSize) {
  const fs::path img = fs::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate /
                       (std::string(test::kTinyDrive) + "_sync") / "image_02/data/0000000000.png";
  const auto r = read_image(img, {155, 47, 3});
  ASSERT_TRUE(r.ok()) << r.error().describe();
}

}  // namespace
}  // namespace rs::io
