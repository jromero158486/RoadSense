#include <gtest/gtest.h>

#include <sstream>
#include <string>

#include "roadsense/io/drive.hpp"
#include "roadsense/preprocess/sync.hpp"
#include "roadsense/synth/synthetic_drive.hpp"
#include "test_support.hpp"

namespace rs::pre {
namespace {

namespace fs = std::filesystem;

std::vector<Timestamp> ms(std::initializer_list<std::int64_t> v) {
  std::vector<Timestamp> out;
  for (const auto x : v) {
    out.push_back(Timestamp{x * 1'000'000});
  }
  return out;
}

fs::path tiny_date() { return fs::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate; }

TEST(NearestIndex, EdgesAndTies) {
  const auto s = ms({10, 20, 30});
  EXPECT_FALSE(nearest_index({}, Timestamp{0}).has_value());
  EXPECT_EQ(nearest_index(s, Timestamp{0}), 0U);
  EXPECT_EQ(nearest_index(s, Timestamp{99'000'000}), 2U);
  EXPECT_EQ(nearest_index(s, Timestamp{14'000'000}), 0U);
  EXPECT_EQ(nearest_index(s, Timestamp{16'000'000}), 1U);
  EXPECT_EQ(nearest_index(s, Timestamp{15'000'000}), 0U);  // tie -> earlier
  EXPECT_EQ(nearest_index(s, Timestamp{20'000'000}), 1U);
}

TEST(Synchronize, ToleranceAndDropping) {
  const auto ref = ms({0, 100, 200, 300});
  const auto a = ms({2, 98, 260, 301});  // frame 2 has no partner within 10 ms
  const std::vector<StreamTimes> streams{{"a", a, 10'000'000}};
  const auto r = synchronize(ref, streams);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r->frames.size(), 3U);
  EXPECT_EQ(r->dropped_frames, 1U);
  EXPECT_EQ(r->frames[2].reference_index, 3U);
  EXPECT_EQ(r->frames[1].residual_ns[0], -2'000'000);
  EXPECT_EQ(r->stats[0].unmatched, 1U);
  EXPECT_NEAR(r->stats[0].max_abs_residual_ms, 2.0, 1e-12);
  EXPECT_NEAR(r->stats[0].mean_abs_residual_ms, 5.0 / 3.0, 1e-12);

  SyncOptions keep;
  keep.require_all = false;
  const auto all = synchronize(ref, streams, keep);
  ASSERT_TRUE(all.ok());
  EXPECT_EQ(all->frames.size(), 4U);
  EXPECT_FALSE(all->frames[2].match[0].has_value());
}

TEST(Synchronize, OneToOneKeepsTheCloserFrame) {
  const auto ref = ms({0, 100, 200});
  const auto a = ms({0, 160, 400});  // 160 is the nearest sample for both 100 (60) and 200 (40)
  const std::vector<StreamTimes> streams{{"a", a, 70'000'000}};
  SyncOptions opts;
  opts.require_all = false;
  const auto r = synchronize(ref, streams, opts);
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r->frames[1].match[0].has_value());
  EXPECT_EQ(r->frames[2].match[0], 1U);
  opts.one_to_one = false;
  const auto dup = synchronize(ref, streams, opts);
  ASSERT_TRUE(dup.ok());
  EXPECT_EQ(dup->frames[1].match[0], 1U);
  EXPECT_EQ(dup->frames[2].match[0], 1U);
}

TEST(Synchronize, RejectsBadInput) {
  const auto ref = ms({0, 100});
  EXPECT_EQ(synchronize({}, {}).error().code, ErrorCode::kInvalidArgument);
  const auto back = ms({100, 0});
  EXPECT_EQ(synchronize(back, {}).error().code, ErrorCode::kInconsistent);
  const auto five_twice = ms({5, 5});
  const auto five = ms({5});
  const std::vector<StreamTimes> dup{{"a", five_twice, 1}};
  EXPECT_EQ(synchronize(ref, dup).error().code, ErrorCode::kInconsistent);
  const std::vector<StreamTimes> tol{{"a", five, 0}};
  EXPECT_EQ(synchronize(ref, tol).error().code, ErrorCode::kInvalidArgument);
}

TEST(SynchronizeDrive, MatchesGeneratorFrameTableAndOfficialSync) {
  const auto extract = io::open_drive(tiny_date() / (std::string(test::kTinyDrive) + "_extract"));
  const auto official = io::open_drive(tiny_date() / (std::string(test::kTinyDrive) + "_sync"));
  ASSERT_TRUE(extract.ok() && official.ok());
  std::vector<std::string> names;
  const auto r = synchronize_drive(*extract, names);
  ASSERT_TRUE(r.ok()) << r.error().describe();

  // truth/frames.csv: sync_index,velodyne_index,image_00_index,image_02_index,oxts_index
  const auto lines =
      test::read_lines(tiny_date() / (std::string(test::kTinyDrive) + "_truth") / "frames.csv");
  ASSERT_EQ(r->frames.size(), lines.size() - 1);
  const auto col = [&](const std::string& n) {
    return static_cast<std::size_t>(std::find(names.begin(), names.end(), n) - names.begin());
  };
  for (std::size_t f = 0; f + 1 < lines.size(); ++f) {
    std::string l = lines[f + 1];
    std::replace(l.begin(), l.end(), ',', ' ');
    std::istringstream in(l);
    std::size_t sync_i = 0, velo = 0, cam0 = 0, cam2 = 0, oxts = 0;
    in >> sync_i >> velo >> cam0 >> cam2 >> oxts;
    const SyncedFrame& fr = r->frames[f];
    EXPECT_EQ(fr.reference_index, cam0);
    EXPECT_EQ(fr.match[col("velodyne_points")], velo);
    EXPECT_EQ(fr.match[col("image_02")], cam2);
    EXPECT_EQ(fr.match[col("oxts")], oxts);
  }

  const auto cmp = compare_with_official(*extract, *official, *r, names);
  ASSERT_TRUE(cmp.ok());
  EXPECT_EQ(cmp->official_unmapped, 0U);
  EXPECT_EQ(cmp->common_frames, cmp->official_frames);
  EXPECT_EQ(cmp->identical_frames, cmp->official_frames);
}

TEST(SynchronizeDrive, DroppedCameraFrameRemovesOnlyThatFrame) {
  test::TempDir tmp("sync_drop");
  auto cfg = synth::tiny_preset();
  cfg.drop_image_02_frame = 2;
  const auto summary = synth::write_synthetic_drive(tmp.path(), cfg);
  ASSERT_TRUE(summary.ok()) << summary.error().describe();
  const auto extract = io::open_drive(summary->extract_dir);
  ASSERT_TRUE(extract.ok()) << extract.error().describe();
  std::vector<std::string> names;
  const auto r = synchronize_drive(*extract, names);
  ASSERT_TRUE(r.ok());
  const auto base = synchronize_drive(
      *io::open_drive(tiny_date() / (std::string(test::kTinyDrive) + "_extract")), names);
  ASSERT_TRUE(base.ok());
  EXPECT_EQ(r->frames.size() + 1, base->frames.size());
}

TEST(SynchronizeDrive, RequiresReferenceCamera) {
  io::Drive d;
  std::vector<std::string> names;
  EXPECT_EQ(synchronize_drive(d, names).error().code, ErrorCode::kMissing);
}

}  // namespace
}  // namespace rs::pre
