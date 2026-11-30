#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "roadsense/io/oxts.hpp"
#include "roadsense/vehicle/can_bus.hpp"
#include "rs_ecu/e2e.h"
#include "rs_ecu/vehicle_can.h"
#include "test_support.hpp"

namespace rs::veh {
namespace {

// 4 s of 10 Hz OXTS: speed ramps 10 -> 14 m/s, gentle yaw and accelerations.
std::vector<io::OxtsSample> ramp_samples() {
  std::vector<io::OxtsSample> out;
  for (int i = 0; i <= 40; ++i) {
    io::OxtsSample s;
    s.t.ns = 1'317'376'000'000'000'000 + (static_cast<std::int64_t>(i) * 100'000'000) +
             ((i % 3) * 1'000'000);  // 0..2 ms jitter like the real logger
    s.packet.vf = 10.0 + (0.1 * i);
    s.packet.wz = 0.05 * std::sin(0.2 * i);
    s.packet.ax = 1.0;
    s.packet.ay = -0.3 + (0.01 * i);
    out.push_back(s);
  }
  return out;
}

TEST(CanBus, EncodesTwoMessagesPerCycleWithValidE2E) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok()) << log.error().describe();
  EXPECT_EQ(log->reference.size(), 401U);
  ASSERT_EQ(log->frames.size(), 802U);
  EXPECT_EQ(log->frames[0].id, RS_MSG_VEH_DYN_1_ID);
  EXPECT_EQ(log->frames[1].id, RS_MSG_VEH_DYN_2_ID);
  EXPECT_EQ(log->frames[1].t_us, kDyn2OffsetUs);
  rs_e2e_rx_t rx;
  rs_e2e_reset(&rx);
  for (std::size_t k = 0; k < log->frames.size(); k += 2) {
    rs_can_frame_t f{};
    f.id = log->frames[k].id;
    f.dlc = log->frames[k].dlc;
    std::copy(std::begin(log->frames[k].data), std::end(log->frames[k].data), std::begin(f.data));
    const auto r = rs_e2e_check(&rx, rs_messages[0].data_id, 3, &f);
    ASSERT_TRUE(r == RS_E2E_OK || (k == 0 && r == RS_E2E_INITIAL)) << "frame " << k;
  }
}

TEST(CanBus, RejectsUnusableInput) {
  auto s = ramp_samples();
  EXPECT_FALSE(encode_oxts(std::span(s).first(1)).ok());
  s[5].t = s[4].t;
  EXPECT_EQ(encode_oxts(s).error().code, ErrorCode::kInconsistent);
}

TEST(CanBus, SenderSaturatesImplausibleValues) {
  auto s = ramp_samples();
  for (auto& p : s) {
    p.packet.vf = 250.0;  // 900 km/h
  }
  const auto log = encode_oxts(s);
  ASSERT_TRUE(log.ok());
  const auto r = analyse_clean(*log);
  EXPECT_EQ(r.replay.stats.range_errors, 0U);
}

TEST(CanBus, CleanReplayIsQuantisationExact) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok());
  const auto r = analyse_clean(*log);
  const auto& st = r.replay.stats;
  EXPECT_EQ(st.frames_rx, 802U);
  EXPECT_EQ(st.crc_errors + st.repeated + st.lost_frames + st.wrong_sequence + st.timeouts +
                st.range_errors + st.gradient_errors + st.queue_overflows + st.fault_entries,
            0U);
  EXPECT_EQ(r.steps_all_valid, r.replay.steps);
  // Bound: half an LSB of the CAN signal plus half a base unit (mm/s, urad/s) from to_base_units.
  EXPECT_LE(r.decode_error[RS_SIG_SPEED].max_abs, 0.0055 + 1e-9);
  EXPECT_LE(r.decode_error[RS_SIG_YAW_RATE].max_abs, 0.0000505 + 1e-9);
  EXPECT_LE(r.decode_error[RS_SIG_ACCEL_X].max_abs, 0.0005 + 1e-9);
  EXPECT_GT(r.decode_error[RS_SIG_SPEED].samples, 390U);
  EXPECT_LT(r.filter_error[RS_SIG_SPEED].max_abs, 0.05);  // ~4 cycles of lag on a 1 m/s^2 ramp
}

TEST(CanBus, ReplayIsDeterministic) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok());
  EXPECT_EQ(analyse_clean(*log).replay.checksum, analyse_clean(*log).replay.checksum);
}

TEST(CanBus, CandumpRoundTrip) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok());
  const std::string text = to_candump(log->frames, log->t0_ns);
  EXPECT_EQ(text.substr(0, 20), "(1317376000.000000) ");
  const auto back = parse_candump(text);
  ASSERT_TRUE(back.ok()) << back.error().describe();
  ASSERT_EQ(back->size(), log->frames.size());
  for (std::size_t i = 0; i < back->size(); ++i) {
    EXPECT_EQ((*back)[i].t_us, log->frames[i].t_us);
    EXPECT_EQ((*back)[i].id, log->frames[i].id);
    EXPECT_TRUE(std::equal(std::begin((*back)[i].data), std::end((*back)[i].data),
                           std::begin(log->frames[i].data)));
  }
}

TEST(CanBus, CandumpRejectsMalformedLines) {
  EXPECT_FALSE(parse_candump("(1.000000) vcan0 1A0#00112\n").ok());               // odd hex
  EXPECT_FALSE(parse_candump("(1.000000) vcan0 1A0#001122334455667788\n").ok());  // 9 bytes
  EXPECT_FALSE(parse_candump("1A0#0011\n").ok());
  EXPECT_FALSE(parse_candump("(1.000000) vcan0 800#00\n").ok());  // 11-bit id only
  const auto back = parse_candump("(2.000000) vcan0 1A0#00\n(1.000000) vcan0 1A0#00\n");
  ASSERT_FALSE(back.ok());
  EXPECT_EQ(back.error().line, 2U);
}

TEST(CanBus, CArrayListsEveryFrame) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok());
  const std::string c = to_c_array(std::span(log->frames).first(3));
  EXPECT_NE(c.find("const rs_log_frame_t rs_log[] = {"), std::string::npos);
  EXPECT_NE(c.find("const uint32_t rs_log_len = 3U;"), std::string::npos);
  EXPECT_NE(c.find("{5000U, 0x1A1U, 8U, {"), std::string::npos);
}

TEST(CanBus, EveryInjectedFaultIsDetectedAndTheEcuRecovers) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok());
  const FaultyLog faulty = inject_faults(*log);
  ASSERT_EQ(faulty.events.size(), 7U);  // t = 0.3 .. 3.3 s
  const FaultReport r = analyse_faults(faulty);
  EXPECT_EQ(r.injected, 7U);
  EXPECT_EQ(r.detected, r.injected);
  for (std::size_t k = 0; k < kFaultKindCount; ++k) {
    EXPECT_EQ(r.by_kind[k].detected, r.by_kind[k].injected) << to_string(static_cast<FaultKind>(k));
    EXPECT_GE(r.by_kind[k].injected, 1U);
  }
  EXPECT_TRUE(r.recovered);
  EXPECT_GT(r.steps_not_valid, 0U);
  EXPECT_EQ(r.replay.stats.timeouts, 1U);
  // 2 from the short loss + 1 behind each of the 2 rejected bit-flip frames.
  EXPECT_EQ(r.replay.stats.lost_frames, 4U);
}

TEST(CanBus, FaultInjectionIsSeeded) {
  const auto log = encode_oxts(ramp_samples());
  ASSERT_TRUE(log.ok());
  const auto a = inject_faults(*log, {.seed = 7});
  const auto b = inject_faults(*log, {.seed = 7});
  ASSERT_EQ(a.frames.size(), b.frames.size());
  EXPECT_EQ(analyse_faults(a).replay.checksum, analyse_faults(b).replay.checksum);
}

TEST(CanBus, PingPongExtendsWithoutDiscontinuities) {
  const auto s = ramp_samples();
  const auto shortened = std::span(s).first(6);  // 0.5 s
  const auto ext = ping_pong(shortened, 2.0);
  ASSERT_GE(ext.size(), 21U);
  EXPECT_GE(ext.back().t.ns - ext.front().t.ns, 2'000'000'000);
  for (std::size_t i = 1; i < ext.size(); ++i) {
    EXPECT_GT(ext[i].t.ns, ext[i - 1].t.ns);
    EXPECT_LE(std::abs(ext[i].packet.vf - ext[i - 1].packet.vf), 0.1 + 1e-9);
  }
  EXPECT_EQ(ext[6].packet.vf, s[4].packet.vf);  // mirrored at the end of the drive
  EXPECT_EQ(ping_pong(s, 1.0).size(), s.size());
  const auto log = encode_oxts(ext);
  ASSERT_TRUE(log.ok());
  EXPECT_EQ(analyse_clean(*log).replay.stats.gradient_errors, 0U);
}

TEST(CanBus, SyntheticFixtureDrive) {
  test::TempDir tmp("can_fixture");
  const auto date = test::copy_tiny_fixture(tmp.path());
  const auto oxts =
      io::read_oxts_sensor(date / (std::string(test::kTinyDrive) + "_extract") / "oxts");
  ASSERT_TRUE(oxts.ok()) << oxts.error().describe();
  const auto log = encode_oxts(*oxts);
  ASSERT_TRUE(log.ok()) << log.error().describe();
  const auto r = analyse_clean(*log);
  EXPECT_EQ(r.replay.stats.crc_errors + r.replay.stats.gradient_errors + r.replay.stats.timeouts,
            0U);
  EXPECT_LE(r.decode_error[RS_SIG_SPEED].max_abs, 0.0055 + 1e-9);
}

}  // namespace
}  // namespace rs::veh
