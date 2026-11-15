/** @file
 *	@brief MAVLink comm testsuite protocol generated from marsh.xml
 *	@see http://mavlink.org
 */

#pragma once

#include <gtest/gtest.h>
#include "marsh.hpp"

#ifdef TEST_INTEROP
using namespace mavlink;
#undef MAVLINK_HELPER
#include "mavlink.h"
#endif


TEST(marsh, CONTROL_LOADING_AXIS)
{
    mavlink::mavlink_message_t msg;
    mavlink::MsgMap map1(msg);
    mavlink::MsgMap map2(msg);

    mavlink::marsh::msg::CONTROL_LOADING_AXIS packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.axis = 53;
    packet_in.position = 45.0;
    packet_in.velocity = 73.0;
    packet_in.force = 101.0;

    mavlink::marsh::msg::CONTROL_LOADING_AXIS packet1{};
    mavlink::marsh::msg::CONTROL_LOADING_AXIS packet2{};

    packet1 = packet_in;

    //std::cout << packet1.to_yaml() << std::endl;

    packet1.serialize(map1);

    mavlink::mavlink_finalize_message(&msg, 1, 1, packet1.MIN_LENGTH, packet1.LENGTH, packet1.CRC_EXTRA);

    packet2.deserialize(map2);

    EXPECT_EQ(packet1.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet1.axis, packet2.axis);
    EXPECT_EQ(packet1.position, packet2.position);
    EXPECT_EQ(packet1.velocity, packet2.velocity);
    EXPECT_EQ(packet1.force, packet2.force);
}

#ifdef TEST_INTEROP
TEST(marsh_interop, CONTROL_LOADING_AXIS)
{
    mavlink_message_t msg;

    // to get nice print
    memset(&msg, 0, sizeof(msg));

    mavlink_control_loading_axis_t packet_c {
         963497464, 45.0, 73.0, 101.0, 53
    };

    mavlink::marsh::msg::CONTROL_LOADING_AXIS packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.axis = 53;
    packet_in.position = 45.0;
    packet_in.velocity = 73.0;
    packet_in.force = 101.0;

    mavlink::marsh::msg::CONTROL_LOADING_AXIS packet2{};

    mavlink_msg_control_loading_axis_encode(1, 1, &msg, &packet_c);

    // simulate message-handling callback
    [&packet2](const mavlink_message_t *cmsg) {
        MsgMap map2(cmsg);

        packet2.deserialize(map2);
    } (&msg);

    EXPECT_EQ(packet_in.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet_in.axis, packet2.axis);
    EXPECT_EQ(packet_in.position, packet2.position);
    EXPECT_EQ(packet_in.velocity, packet2.velocity);
    EXPECT_EQ(packet_in.force, packet2.force);

#ifdef PRINT_MSG
    PRINT_MSG(msg);
#endif
}
#endif

TEST(marsh, MOTION_PLATFORM_STATE)
{
    mavlink::mavlink_message_t msg;
    mavlink::MsgMap map1(msg);
    mavlink::MsgMap map2(msg);

    mavlink::marsh::msg::MOTION_PLATFORM_STATE packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.health = 233;
    packet_in.mode = 44;
    packet_in.x = 45.0;
    packet_in.y = 73.0;
    packet_in.z = 101.0;
    packet_in.roll = 129.0;
    packet_in.pitch = 157.0;
    packet_in.yaw = 185.0;
    packet_in.vel_x = 213.0;
    packet_in.vel_y = 241.0;
    packet_in.vel_z = 269.0;
    packet_in.vel_roll = 297.0;
    packet_in.vel_pitch = 325.0;
    packet_in.vel_yaw = 353.0;
    packet_in.acc_x = 381.0;
    packet_in.acc_y = 409.0;
    packet_in.acc_z = 437.0;
    packet_in.acc_roll = 465.0;
    packet_in.acc_pitch = 493.0;
    packet_in.acc_yaw = 521.0;

    mavlink::marsh::msg::MOTION_PLATFORM_STATE packet1{};
    mavlink::marsh::msg::MOTION_PLATFORM_STATE packet2{};

    packet1 = packet_in;

    //std::cout << packet1.to_yaml() << std::endl;

    packet1.serialize(map1);

    mavlink::mavlink_finalize_message(&msg, 1, 1, packet1.MIN_LENGTH, packet1.LENGTH, packet1.CRC_EXTRA);

    packet2.deserialize(map2);

    EXPECT_EQ(packet1.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet1.health, packet2.health);
    EXPECT_EQ(packet1.mode, packet2.mode);
    EXPECT_EQ(packet1.x, packet2.x);
    EXPECT_EQ(packet1.y, packet2.y);
    EXPECT_EQ(packet1.z, packet2.z);
    EXPECT_EQ(packet1.roll, packet2.roll);
    EXPECT_EQ(packet1.pitch, packet2.pitch);
    EXPECT_EQ(packet1.yaw, packet2.yaw);
    EXPECT_EQ(packet1.vel_x, packet2.vel_x);
    EXPECT_EQ(packet1.vel_y, packet2.vel_y);
    EXPECT_EQ(packet1.vel_z, packet2.vel_z);
    EXPECT_EQ(packet1.vel_roll, packet2.vel_roll);
    EXPECT_EQ(packet1.vel_pitch, packet2.vel_pitch);
    EXPECT_EQ(packet1.vel_yaw, packet2.vel_yaw);
    EXPECT_EQ(packet1.acc_x, packet2.acc_x);
    EXPECT_EQ(packet1.acc_y, packet2.acc_y);
    EXPECT_EQ(packet1.acc_z, packet2.acc_z);
    EXPECT_EQ(packet1.acc_roll, packet2.acc_roll);
    EXPECT_EQ(packet1.acc_pitch, packet2.acc_pitch);
    EXPECT_EQ(packet1.acc_yaw, packet2.acc_yaw);
}

#ifdef TEST_INTEROP
TEST(marsh_interop, MOTION_PLATFORM_STATE)
{
    mavlink_message_t msg;

    // to get nice print
    memset(&msg, 0, sizeof(msg));

    mavlink_motion_platform_state_t packet_c {
         963497464, 45.0, 73.0, 101.0, 129.0, 157.0, 185.0, 213.0, 241.0, 269.0, 297.0, 325.0, 353.0, 381.0, 409.0, 437.0, 465.0, 493.0, 521.0, 233, 44
    };

    mavlink::marsh::msg::MOTION_PLATFORM_STATE packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.health = 233;
    packet_in.mode = 44;
    packet_in.x = 45.0;
    packet_in.y = 73.0;
    packet_in.z = 101.0;
    packet_in.roll = 129.0;
    packet_in.pitch = 157.0;
    packet_in.yaw = 185.0;
    packet_in.vel_x = 213.0;
    packet_in.vel_y = 241.0;
    packet_in.vel_z = 269.0;
    packet_in.vel_roll = 297.0;
    packet_in.vel_pitch = 325.0;
    packet_in.vel_yaw = 353.0;
    packet_in.acc_x = 381.0;
    packet_in.acc_y = 409.0;
    packet_in.acc_z = 437.0;
    packet_in.acc_roll = 465.0;
    packet_in.acc_pitch = 493.0;
    packet_in.acc_yaw = 521.0;

    mavlink::marsh::msg::MOTION_PLATFORM_STATE packet2{};

    mavlink_msg_motion_platform_state_encode(1, 1, &msg, &packet_c);

    // simulate message-handling callback
    [&packet2](const mavlink_message_t *cmsg) {
        MsgMap map2(cmsg);

        packet2.deserialize(map2);
    } (&msg);

    EXPECT_EQ(packet_in.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet_in.health, packet2.health);
    EXPECT_EQ(packet_in.mode, packet2.mode);
    EXPECT_EQ(packet_in.x, packet2.x);
    EXPECT_EQ(packet_in.y, packet2.y);
    EXPECT_EQ(packet_in.z, packet2.z);
    EXPECT_EQ(packet_in.roll, packet2.roll);
    EXPECT_EQ(packet_in.pitch, packet2.pitch);
    EXPECT_EQ(packet_in.yaw, packet2.yaw);
    EXPECT_EQ(packet_in.vel_x, packet2.vel_x);
    EXPECT_EQ(packet_in.vel_y, packet2.vel_y);
    EXPECT_EQ(packet_in.vel_z, packet2.vel_z);
    EXPECT_EQ(packet_in.vel_roll, packet2.vel_roll);
    EXPECT_EQ(packet_in.vel_pitch, packet2.vel_pitch);
    EXPECT_EQ(packet_in.vel_yaw, packet2.vel_yaw);
    EXPECT_EQ(packet_in.acc_x, packet2.acc_x);
    EXPECT_EQ(packet_in.acc_y, packet2.acc_y);
    EXPECT_EQ(packet_in.acc_z, packet2.acc_z);
    EXPECT_EQ(packet_in.acc_roll, packet2.acc_roll);
    EXPECT_EQ(packet_in.acc_pitch, packet2.acc_pitch);
    EXPECT_EQ(packet_in.acc_yaw, packet2.acc_yaw);

#ifdef PRINT_MSG
    PRINT_MSG(msg);
#endif
}
#endif

TEST(marsh, REXROTH_MOTION_PLATFORM)
{
    mavlink::mavlink_message_t msg;
    mavlink::MsgMap map1(msg);
    mavlink::MsgMap map2(msg);

    mavlink::marsh::msg::REXROTH_MOTION_PLATFORM packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.frame_count = 963497672;
    packet_in.motion_status = 963497880;
    packet_in.error_code = 1;
    packet_in.actuator1 = 101.0;
    packet_in.actuator2 = 129.0;
    packet_in.actuator3 = 157.0;
    packet_in.actuator4 = 185.0;
    packet_in.actuator5 = 213.0;
    packet_in.actuator6 = 241.0;
    packet_in.platform_setpoint_x = 269.0;
    packet_in.platform_setpoint_y = 297.0;
    packet_in.platform_setpoint_z = 325.0;
    packet_in.platform_setpoint_roll = 353.0;
    packet_in.platform_setpoint_pitch = 381.0;
    packet_in.platform_setpoint_yaw = 409.0;
    packet_in.effect_setpoint_x = 437.0;
    packet_in.effect_setpoint_y = 465.0;
    packet_in.effect_setpoint_z = 493.0;
    packet_in.effect_setpoint_roll = 521.0;
    packet_in.effect_setpoint_pitch = 549.0;
    packet_in.effect_setpoint_yaw = 577.0;

    mavlink::marsh::msg::REXROTH_MOTION_PLATFORM packet1{};
    mavlink::marsh::msg::REXROTH_MOTION_PLATFORM packet2{};

    packet1 = packet_in;

    //std::cout << packet1.to_yaml() << std::endl;

    packet1.serialize(map1);

    mavlink::mavlink_finalize_message(&msg, 1, 1, packet1.MIN_LENGTH, packet1.LENGTH, packet1.CRC_EXTRA);

    packet2.deserialize(map2);

    EXPECT_EQ(packet1.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet1.frame_count, packet2.frame_count);
    EXPECT_EQ(packet1.motion_status, packet2.motion_status);
    EXPECT_EQ(packet1.error_code, packet2.error_code);
    EXPECT_EQ(packet1.actuator1, packet2.actuator1);
    EXPECT_EQ(packet1.actuator2, packet2.actuator2);
    EXPECT_EQ(packet1.actuator3, packet2.actuator3);
    EXPECT_EQ(packet1.actuator4, packet2.actuator4);
    EXPECT_EQ(packet1.actuator5, packet2.actuator5);
    EXPECT_EQ(packet1.actuator6, packet2.actuator6);
    EXPECT_EQ(packet1.platform_setpoint_x, packet2.platform_setpoint_x);
    EXPECT_EQ(packet1.platform_setpoint_y, packet2.platform_setpoint_y);
    EXPECT_EQ(packet1.platform_setpoint_z, packet2.platform_setpoint_z);
    EXPECT_EQ(packet1.platform_setpoint_roll, packet2.platform_setpoint_roll);
    EXPECT_EQ(packet1.platform_setpoint_pitch, packet2.platform_setpoint_pitch);
    EXPECT_EQ(packet1.platform_setpoint_yaw, packet2.platform_setpoint_yaw);
    EXPECT_EQ(packet1.effect_setpoint_x, packet2.effect_setpoint_x);
    EXPECT_EQ(packet1.effect_setpoint_y, packet2.effect_setpoint_y);
    EXPECT_EQ(packet1.effect_setpoint_z, packet2.effect_setpoint_z);
    EXPECT_EQ(packet1.effect_setpoint_roll, packet2.effect_setpoint_roll);
    EXPECT_EQ(packet1.effect_setpoint_pitch, packet2.effect_setpoint_pitch);
    EXPECT_EQ(packet1.effect_setpoint_yaw, packet2.effect_setpoint_yaw);
}

#ifdef TEST_INTEROP
TEST(marsh_interop, REXROTH_MOTION_PLATFORM)
{
    mavlink_message_t msg;

    // to get nice print
    memset(&msg, 0, sizeof(msg));

    mavlink_rexroth_motion_platform_t packet_c {
         963497464, 963497672, 963497880, 101.0, 129.0, 157.0, 185.0, 213.0, 241.0, 269.0, 297.0, 325.0, 353.0, 381.0, 409.0, 437.0, 465.0, 493.0, 521.0, 549.0, 577.0, 1
    };

    mavlink::marsh::msg::REXROTH_MOTION_PLATFORM packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.frame_count = 963497672;
    packet_in.motion_status = 963497880;
    packet_in.error_code = 1;
    packet_in.actuator1 = 101.0;
    packet_in.actuator2 = 129.0;
    packet_in.actuator3 = 157.0;
    packet_in.actuator4 = 185.0;
    packet_in.actuator5 = 213.0;
    packet_in.actuator6 = 241.0;
    packet_in.platform_setpoint_x = 269.0;
    packet_in.platform_setpoint_y = 297.0;
    packet_in.platform_setpoint_z = 325.0;
    packet_in.platform_setpoint_roll = 353.0;
    packet_in.platform_setpoint_pitch = 381.0;
    packet_in.platform_setpoint_yaw = 409.0;
    packet_in.effect_setpoint_x = 437.0;
    packet_in.effect_setpoint_y = 465.0;
    packet_in.effect_setpoint_z = 493.0;
    packet_in.effect_setpoint_roll = 521.0;
    packet_in.effect_setpoint_pitch = 549.0;
    packet_in.effect_setpoint_yaw = 577.0;

    mavlink::marsh::msg::REXROTH_MOTION_PLATFORM packet2{};

    mavlink_msg_rexroth_motion_platform_encode(1, 1, &msg, &packet_c);

    // simulate message-handling callback
    [&packet2](const mavlink_message_t *cmsg) {
        MsgMap map2(cmsg);

        packet2.deserialize(map2);
    } (&msg);

    EXPECT_EQ(packet_in.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet_in.frame_count, packet2.frame_count);
    EXPECT_EQ(packet_in.motion_status, packet2.motion_status);
    EXPECT_EQ(packet_in.error_code, packet2.error_code);
    EXPECT_EQ(packet_in.actuator1, packet2.actuator1);
    EXPECT_EQ(packet_in.actuator2, packet2.actuator2);
    EXPECT_EQ(packet_in.actuator3, packet2.actuator3);
    EXPECT_EQ(packet_in.actuator4, packet2.actuator4);
    EXPECT_EQ(packet_in.actuator5, packet2.actuator5);
    EXPECT_EQ(packet_in.actuator6, packet2.actuator6);
    EXPECT_EQ(packet_in.platform_setpoint_x, packet2.platform_setpoint_x);
    EXPECT_EQ(packet_in.platform_setpoint_y, packet2.platform_setpoint_y);
    EXPECT_EQ(packet_in.platform_setpoint_z, packet2.platform_setpoint_z);
    EXPECT_EQ(packet_in.platform_setpoint_roll, packet2.platform_setpoint_roll);
    EXPECT_EQ(packet_in.platform_setpoint_pitch, packet2.platform_setpoint_pitch);
    EXPECT_EQ(packet_in.platform_setpoint_yaw, packet2.platform_setpoint_yaw);
    EXPECT_EQ(packet_in.effect_setpoint_x, packet2.effect_setpoint_x);
    EXPECT_EQ(packet_in.effect_setpoint_y, packet2.effect_setpoint_y);
    EXPECT_EQ(packet_in.effect_setpoint_z, packet2.effect_setpoint_z);
    EXPECT_EQ(packet_in.effect_setpoint_roll, packet2.effect_setpoint_roll);
    EXPECT_EQ(packet_in.effect_setpoint_pitch, packet2.effect_setpoint_pitch);
    EXPECT_EQ(packet_in.effect_setpoint_yaw, packet2.effect_setpoint_yaw);

#ifdef PRINT_MSG
    PRINT_MSG(msg);
#endif
}
#endif

TEST(marsh, MOTION_CUE_EXTRA)
{
    mavlink::mavlink_message_t msg;
    mavlink::MsgMap map1(msg);
    mavlink::MsgMap map2(msg);

    mavlink::marsh::msg::MOTION_CUE_EXTRA packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.vel_roll = 45.0;
    packet_in.vel_pitch = 73.0;
    packet_in.vel_yaw = 101.0;
    packet_in.acc_x = 129.0;
    packet_in.acc_y = 157.0;
    packet_in.acc_z = 185.0;

    mavlink::marsh::msg::MOTION_CUE_EXTRA packet1{};
    mavlink::marsh::msg::MOTION_CUE_EXTRA packet2{};

    packet1 = packet_in;

    //std::cout << packet1.to_yaml() << std::endl;

    packet1.serialize(map1);

    mavlink::mavlink_finalize_message(&msg, 1, 1, packet1.MIN_LENGTH, packet1.LENGTH, packet1.CRC_EXTRA);

    packet2.deserialize(map2);

    EXPECT_EQ(packet1.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet1.vel_roll, packet2.vel_roll);
    EXPECT_EQ(packet1.vel_pitch, packet2.vel_pitch);
    EXPECT_EQ(packet1.vel_yaw, packet2.vel_yaw);
    EXPECT_EQ(packet1.acc_x, packet2.acc_x);
    EXPECT_EQ(packet1.acc_y, packet2.acc_y);
    EXPECT_EQ(packet1.acc_z, packet2.acc_z);
}

#ifdef TEST_INTEROP
TEST(marsh_interop, MOTION_CUE_EXTRA)
{
    mavlink_message_t msg;

    // to get nice print
    memset(&msg, 0, sizeof(msg));

    mavlink_motion_cue_extra_t packet_c {
         963497464, 45.0, 73.0, 101.0, 129.0, 157.0, 185.0
    };

    mavlink::marsh::msg::MOTION_CUE_EXTRA packet_in{};
    packet_in.time_boot_ms = 963497464;
    packet_in.vel_roll = 45.0;
    packet_in.vel_pitch = 73.0;
    packet_in.vel_yaw = 101.0;
    packet_in.acc_x = 129.0;
    packet_in.acc_y = 157.0;
    packet_in.acc_z = 185.0;

    mavlink::marsh::msg::MOTION_CUE_EXTRA packet2{};

    mavlink_msg_motion_cue_extra_encode(1, 1, &msg, &packet_c);

    // simulate message-handling callback
    [&packet2](const mavlink_message_t *cmsg) {
        MsgMap map2(cmsg);

        packet2.deserialize(map2);
    } (&msg);

    EXPECT_EQ(packet_in.time_boot_ms, packet2.time_boot_ms);
    EXPECT_EQ(packet_in.vel_roll, packet2.vel_roll);
    EXPECT_EQ(packet_in.vel_pitch, packet2.vel_pitch);
    EXPECT_EQ(packet_in.vel_yaw, packet2.vel_yaw);
    EXPECT_EQ(packet_in.acc_x, packet2.acc_x);
    EXPECT_EQ(packet_in.acc_y, packet2.acc_y);
    EXPECT_EQ(packet_in.acc_z, packet2.acc_z);

#ifdef PRINT_MSG
    PRINT_MSG(msg);
#endif
}
#endif

TEST(marsh, EYE_TRACKING_DATA)
{
    mavlink::mavlink_message_t msg;
    mavlink::MsgMap map1(msg);
    mavlink::MsgMap map2(msg);

    mavlink::marsh::msg::EYE_TRACKING_DATA packet_in{};
    packet_in.time_usec = 93372036854775807ULL;
    packet_in.sensor_id = 149;
    packet_in.gaze_origin_x = 73.0;
    packet_in.gaze_origin_y = 101.0;
    packet_in.gaze_origin_z = 129.0;
    packet_in.gaze_direction_x = 157.0;
    packet_in.gaze_direction_y = 185.0;
    packet_in.gaze_direction_z = 213.0;
    packet_in.video_gaze_x = 241.0;
    packet_in.video_gaze_y = 269.0;
    packet_in.surface_id = 216;
    packet_in.surface_gaze_x = 297.0;
    packet_in.surface_gaze_y = 325.0;

    mavlink::marsh::msg::EYE_TRACKING_DATA packet1{};
    mavlink::marsh::msg::EYE_TRACKING_DATA packet2{};

    packet1 = packet_in;

    //std::cout << packet1.to_yaml() << std::endl;

    packet1.serialize(map1);

    mavlink::mavlink_finalize_message(&msg, 1, 1, packet1.MIN_LENGTH, packet1.LENGTH, packet1.CRC_EXTRA);

    packet2.deserialize(map2);

    EXPECT_EQ(packet1.time_usec, packet2.time_usec);
    EXPECT_EQ(packet1.sensor_id, packet2.sensor_id);
    EXPECT_EQ(packet1.gaze_origin_x, packet2.gaze_origin_x);
    EXPECT_EQ(packet1.gaze_origin_y, packet2.gaze_origin_y);
    EXPECT_EQ(packet1.gaze_origin_z, packet2.gaze_origin_z);
    EXPECT_EQ(packet1.gaze_direction_x, packet2.gaze_direction_x);
    EXPECT_EQ(packet1.gaze_direction_y, packet2.gaze_direction_y);
    EXPECT_EQ(packet1.gaze_direction_z, packet2.gaze_direction_z);
    EXPECT_EQ(packet1.video_gaze_x, packet2.video_gaze_x);
    EXPECT_EQ(packet1.video_gaze_y, packet2.video_gaze_y);
    EXPECT_EQ(packet1.surface_id, packet2.surface_id);
    EXPECT_EQ(packet1.surface_gaze_x, packet2.surface_gaze_x);
    EXPECT_EQ(packet1.surface_gaze_y, packet2.surface_gaze_y);
}

#ifdef TEST_INTEROP
TEST(marsh_interop, EYE_TRACKING_DATA)
{
    mavlink_message_t msg;

    // to get nice print
    memset(&msg, 0, sizeof(msg));

    mavlink_eye_tracking_data_t packet_c {
         93372036854775807ULL, 73.0, 101.0, 129.0, 157.0, 185.0, 213.0, 241.0, 269.0, 297.0, 325.0, 149, 216
    };

    mavlink::marsh::msg::EYE_TRACKING_DATA packet_in{};
    packet_in.time_usec = 93372036854775807ULL;
    packet_in.sensor_id = 149;
    packet_in.gaze_origin_x = 73.0;
    packet_in.gaze_origin_y = 101.0;
    packet_in.gaze_origin_z = 129.0;
    packet_in.gaze_direction_x = 157.0;
    packet_in.gaze_direction_y = 185.0;
    packet_in.gaze_direction_z = 213.0;
    packet_in.video_gaze_x = 241.0;
    packet_in.video_gaze_y = 269.0;
    packet_in.surface_id = 216;
    packet_in.surface_gaze_x = 297.0;
    packet_in.surface_gaze_y = 325.0;

    mavlink::marsh::msg::EYE_TRACKING_DATA packet2{};

    mavlink_msg_eye_tracking_data_encode(1, 1, &msg, &packet_c);

    // simulate message-handling callback
    [&packet2](const mavlink_message_t *cmsg) {
        MsgMap map2(cmsg);

        packet2.deserialize(map2);
    } (&msg);

    EXPECT_EQ(packet_in.time_usec, packet2.time_usec);
    EXPECT_EQ(packet_in.sensor_id, packet2.sensor_id);
    EXPECT_EQ(packet_in.gaze_origin_x, packet2.gaze_origin_x);
    EXPECT_EQ(packet_in.gaze_origin_y, packet2.gaze_origin_y);
    EXPECT_EQ(packet_in.gaze_origin_z, packet2.gaze_origin_z);
    EXPECT_EQ(packet_in.gaze_direction_x, packet2.gaze_direction_x);
    EXPECT_EQ(packet_in.gaze_direction_y, packet2.gaze_direction_y);
    EXPECT_EQ(packet_in.gaze_direction_z, packet2.gaze_direction_z);
    EXPECT_EQ(packet_in.video_gaze_x, packet2.video_gaze_x);
    EXPECT_EQ(packet_in.video_gaze_y, packet2.video_gaze_y);
    EXPECT_EQ(packet_in.surface_id, packet2.surface_id);
    EXPECT_EQ(packet_in.surface_gaze_x, packet2.surface_gaze_x);
    EXPECT_EQ(packet_in.surface_gaze_y, packet2.surface_gaze_y);

#ifdef PRINT_MSG
    PRINT_MSG(msg);
#endif
}
#endif
