#include <gtest/gtest.h>

#include <CANCodec.hpp>
#include "can_codec_test.pb.h"

#include <atomic>
#include <sstream>
#include <thread>

/* A small DBC that covers the cases the codec has to handle. NO_PROTO and the unknown_signal
 * signal have no protobuf message/field on purpose. */
static const char *TEST_DBC = R"(VERSION ""

NS_ :

BS_:

BU_: ECU

BO_ 256 TEST_STATUS: 8 ECU
 SG_ speed : 0|16@1+ (0.1,0) [0|6553.5] "" ECU
 SG_ count : 16|8@1+ (1,0) [0|255] "" ECU
 SG_ torque : 24|16@1- (0.01,0) [-327.68|327.67] "" ECU
 SG_ mode : 40|2@1+ (1,0) [0|3] "" ECU
 SG_ enabled : 42|1@1+ (1,0) [0|1] "" ECU
 SG_ scaled : 48|8@1+ (0.7,0) [0|178.5] "" ECU
 SG_ unknown_signal : 56|8@1+ (1,0) [0|255] "" ECU

BO_ 2147488308 TEST_EXTENDED: 4 ECU
 SG_ value : 0|32@1+ (1,0) [0|4294967295] "" ECU

BO_ 512 TEST_MUX: 3 ECU
 SG_ page M : 0|8@1+ (1,0) [0|255] "" ECU
 SG_ page_a m0 : 8|16@1+ (1,0) [0|65535] "" ECU
 SG_ page_b m1 : 8|16@1+ (1,0) [0|65535] "" ECU

BO_ 768 NO_PROTO: 1 ECU
 SG_ x : 0|8@1+ (1,0) [0|255] "" ECU
)";

static std::unique_ptr<comms::CANCodec> make_codec() {
    std::istringstream dbc(TEST_DBC);
    return comms::CANCodec::from_dbc(dbc);
}

static can_frame make_frame(canid_t id, std::initializer_list<uint8_t> data) {
    can_frame frame{};
    frame.can_id = id;
    frame.len = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), frame.data);
    return frame;
}

TEST(CANCodecTest, BadDbcReturnsNull) {
    std::istringstream dbc("this is not a dbc");
    EXPECT_EQ(comms::CANCodec::from_dbc(dbc), nullptr);
}

TEST(CANCodecTest, DecodesAllFieldTypes) {
    auto codec = make_codec();
    ASSERT_NE(codec, nullptr);

    // speed 123.4 (raw 1234 = 0x04D2), count 7, torque -1.5 (raw -150 = 0xFF6A),
    // mode FAULT (2) and enabled (bit 42) in byte 5 = 0b110, scaled raw 90
    can_frame frame = make_frame(256, {0xD2, 0x04, 0x07, 0x6A, 0xFF, 0x06, 90, 0x00});

    auto msg = codec->decode(frame);
    ASSERT_NE(msg, nullptr);
    auto *status = dynamic_cast<hytech::test_status *>(msg.get());
    ASSERT_NE(status, nullptr);

    EXPECT_NEAR(status->speed(), 123.4f, 1e-3);
    EXPECT_EQ(status->count(), 7u);
    EXPECT_EQ(status->torque(), -2); // -1.5 rounds away from zero
    EXPECT_EQ(status->mode(), hytech::TEST_MODE_FAULT);
    EXPECT_TRUE(status->enabled());
}

TEST(CANCodecTest, RoundsScaledIntegersInsteadOfTruncating) {
    auto codec = make_codec();

    // 90 * 0.7 is 62.99999999999999 in floating point, truncating would give 62
    can_frame frame = make_frame(256, {0, 0, 0, 0, 0, 0, 90, 0});

    auto msg = codec->decode(frame);
    ASSERT_NE(msg, nullptr);
    EXPECT_EQ(dynamic_cast<hytech::test_status *>(msg.get())->scaled(), 63);
}

TEST(CANCodecTest, SignalWithNoProtoFieldIsSkipped) {
    // unknown_signal has no field in test_status. Before, this was a null pointer dereference.
    auto codec = make_codec();
    can_frame frame = make_frame(256, {0, 0, 0, 0, 0, 0, 0, 0xFF});

    EXPECT_NE(codec->decode(frame), nullptr);
}

TEST(CANCodecTest, UnknownIdsAreSkipped) {
    auto codec = make_codec();

    // Not in the DBC at all, and in the DBC but with no protobuf message
    EXPECT_EQ(codec->decode(make_frame(0x7FF, {1, 2, 3})), nullptr);
    EXPECT_EQ(codec->decode(make_frame(768, {1})), nullptr);

    // Decoding them again still works (and only warns the first time)
    EXPECT_EQ(codec->decode(make_frame(0x7FF, {1, 2, 3})), nullptr);
}

TEST(CANCodecTest, ExtendedFramesMatchDbcExtendedIds) {
    auto codec = make_codec();

    // DBC id 2147488308 is 0x80001234: extended id 0x1234 with bit 31 set, same as CAN_EFF_FLAG
    can_frame frame = make_frame(0x1234 | CAN_EFF_FLAG, {0x78, 0x56, 0x34, 0x12});

    auto msg = codec->decode(frame);
    ASSERT_NE(msg, nullptr);
    EXPECT_EQ(dynamic_cast<hytech::test_extended *>(msg.get())->value(), 0x12345678u);

    // A standard frame with the same 11 bits is a different message
    EXPECT_EQ(codec->decode(make_frame(0x1234 & CAN_SFF_MASK, {0, 0, 0, 0})), nullptr);
}

TEST(CANCodecTest, ErrorAndRemoteFramesAreSkipped) {
    auto codec = make_codec();

    EXPECT_EQ(codec->decode(make_frame(256 | CAN_RTR_FLAG, {})), nullptr);
    EXPECT_EQ(codec->decode(make_frame(CAN_ERR_FLAG | 0x004, {0, 0, 0, 0, 0, 0, 0, 0})), nullptr);
    EXPECT_FALSE(comms::CANCodec::dbc_id(make_frame(256 | CAN_RTR_FLAG, {})).has_value());
}

TEST(CANCodecTest, DecodesOnlyTheActiveMuxSignal) {
    auto codec = make_codec();

    auto page0 = codec->decode(make_frame(512, {0, 0x34, 0x12}));
    ASSERT_NE(page0, nullptr);
    auto *mux0 = dynamic_cast<hytech::test_mux *>(page0.get());
    EXPECT_EQ(mux0->page(), 0u);
    EXPECT_EQ(mux0->page_a(), 0x1234u);
    EXPECT_EQ(mux0->page_b(), 0u);

    auto page1 = codec->decode(make_frame(512, {1, 0x34, 0x12}));
    ASSERT_NE(page1, nullptr);
    auto *mux1 = dynamic_cast<hytech::test_mux *>(page1.get());
    EXPECT_EQ(mux1->page(), 1u);
    EXPECT_EQ(mux1->page_a(), 0u);
    EXPECT_EQ(mux1->page_b(), 0x1234u);
}

TEST(CANCodecTest, EncodeDecodeRoundTrip) {
    auto codec = make_codec();

    hytech::test_status status;
    status.set_speed(55.5f);
    status.set_count(200);
    status.set_torque(-12);
    status.set_mode(hytech::TEST_MODE_ON);
    status.set_enabled(true);

    can_frame frame{};
    ASSERT_EQ(codec->encode(status, &frame), 0);
    EXPECT_EQ(frame.can_id, 256u);
    EXPECT_EQ(frame.len, 8);

    auto decoded = codec->decode(frame);
    ASSERT_NE(decoded, nullptr);
    auto *out = dynamic_cast<hytech::test_status *>(decoded.get());
    EXPECT_NEAR(out->speed(), 55.5f, 1e-3);
    EXPECT_EQ(out->count(), 200u);
    EXPECT_EQ(out->torque(), -12);
    EXPECT_EQ(out->mode(), hytech::TEST_MODE_ON);
    EXPECT_TRUE(out->enabled());
}

TEST(CANCodecTest, EncodeExtendedSetsTheExtendedFlag) {
    auto codec = make_codec();

    hytech::test_extended msg;
    msg.set_value(42);

    can_frame frame{};
    ASSERT_EQ(codec->encode(msg, &frame), 0);
    EXPECT_TRUE(frame.can_id & CAN_EFF_FLAG);
    EXPECT_EQ(frame.can_id & CAN_EFF_MASK, 0x1234u);
}

TEST(CANCodecTest, EncodeUnknownMessageFails) {
    // A codec built from a DBC that doesn't have test_status in it
    hytech::test_status status;
    std::istringstream empty_dbc("VERSION \"\"\n\nNS_ :\n\nBS_:\n\nBU_: ECU\n");
    auto empty_codec = comms::CANCodec::from_dbc(empty_dbc);
    ASSERT_NE(empty_codec, nullptr);

    can_frame frame{};
    EXPECT_EQ(empty_codec->encode(status, &frame), -EINVAL);
}

TEST(CANCodecTest, EncodeWhileDecodingOnAnotherThread) {
    // The receive thread decodes while control code encodes from other threads. Before, the
    // receive thread could insert into the shared message map while encode was reading it.
    // Run this under ThreadSanitizer to catch a race.
    auto codec = make_codec();
    std::atomic<bool> stop{false};

    std::thread rx([&]() {
        uint32_t id = 0;
        while (!stop) {
            // Mix of known and unknown IDs, unknown ones used to insert into the map
            codec->decode(make_frame(256, {1, 2, 3, 4, 5, 6, 7, 8}));
            codec->decode(make_frame(0x700 + (id++ % 16), {1}));
        }
    });

    std::vector<std::thread> tx;
    for (int t = 0; t < 2; t++) {
        tx.emplace_back([&]() {
            hytech::test_status status;
            status.set_count(5);
            for (int i = 0; i < 20000; i++) {
                can_frame frame{};
                EXPECT_EQ(codec->encode(status, &frame), 0);
            }
        });
    }

    for (auto &t : tx) {
        t.join();
    }
    stop = true;
    rx.join();
}
