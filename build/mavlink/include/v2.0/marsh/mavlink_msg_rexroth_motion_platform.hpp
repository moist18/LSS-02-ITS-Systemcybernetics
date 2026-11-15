// MESSAGE REXROTH_MOTION_PLATFORM support class

#pragma once

namespace mavlink {
namespace marsh {
namespace msg {

/**
 * @brief REXROTH_MOTION_PLATFORM message
 *
 * State report specific for eMotion Motion System by Bosch Rexroth B.V. Values applicable to motion platforms in general are sent in MOTION_PLATFORM_STATE with the same timestamp. Actuators are numbered in a clockwise direction when looking from above, starting from the front right. Actuator position is 0 when actuator is in mid-stroke.
 */
struct REXROTH_MOTION_PLATFORM : mavlink::Message {
    static constexpr msgid_t MSG_ID = 52503;
    static constexpr size_t LENGTH = 85;
    static constexpr size_t MIN_LENGTH = 85;
    static constexpr uint8_t CRC_EXTRA = 96;
    static constexpr auto NAME = "REXROTH_MOTION_PLATFORM";


    uint32_t time_boot_ms; /*< [ms] Timestamp (time since system boot). */
    uint32_t frame_count; /*<  Number of message as sent by the Motion System. */
    uint32_t motion_status; /*<  Motion Status variable as sent by the system. */
    uint8_t error_code; /*<  Error code extracted from motion status. */
    float actuator1; /*< [m] Current actuator 1 position. */
    float actuator2; /*< [m] Current actuator 2 position. */
    float actuator3; /*< [m] Current actuator 3 position. */
    float actuator4; /*< [m] Current actuator 4 position. */
    float actuator5; /*< [m] Current actuator 5 position. */
    float actuator6; /*< [m] Current actuator 6 position. */
    float platform_setpoint_x; /*< [m] X axis (surge) platform setpoint, positive forward. */
    float platform_setpoint_y; /*< [m] Y axis (sway) platform setpoint, positive right. */
    float platform_setpoint_z; /*< [m] Z axis (heave) platform setpoint, positive down. */
    float platform_setpoint_roll; /*< [rad] Roll platform setpoint, positive right. */
    float platform_setpoint_pitch; /*< [rad] Pitch platform setpoint, positive nose up. */
    float platform_setpoint_yaw; /*< [rad] Yaw platform setpoint, positive right. */
    float effect_setpoint_x; /*< [m] X axis (surge) special effect setpoint, positive forward. */
    float effect_setpoint_y; /*< [m] Y axis (sway) special effect setpoint, positive right. */
    float effect_setpoint_z; /*< [m] Z axis (heave) special effect setpoint, positive down. */
    float effect_setpoint_roll; /*< [rad] Roll special effect setpoint, positive right. */
    float effect_setpoint_pitch; /*< [rad] Pitch special effect setpoint, positive nose up. */
    float effect_setpoint_yaw; /*< [rad] Yaw special effect setpoint, positive right. */


    inline std::string get_name(void) const override
    {
            return NAME;
    }

    inline Info get_message_info(void) const override
    {
            return { MSG_ID, LENGTH, MIN_LENGTH, CRC_EXTRA };
    }

    inline std::string to_yaml(void) const override
    {
        std::stringstream ss;

        ss << NAME << ":" << std::endl;
        ss << "  time_boot_ms: " << time_boot_ms << std::endl;
        ss << "  frame_count: " << frame_count << std::endl;
        ss << "  motion_status: " << motion_status << std::endl;
        ss << "  error_code: " << +error_code << std::endl;
        ss << "  actuator1: " << actuator1 << std::endl;
        ss << "  actuator2: " << actuator2 << std::endl;
        ss << "  actuator3: " << actuator3 << std::endl;
        ss << "  actuator4: " << actuator4 << std::endl;
        ss << "  actuator5: " << actuator5 << std::endl;
        ss << "  actuator6: " << actuator6 << std::endl;
        ss << "  platform_setpoint_x: " << platform_setpoint_x << std::endl;
        ss << "  platform_setpoint_y: " << platform_setpoint_y << std::endl;
        ss << "  platform_setpoint_z: " << platform_setpoint_z << std::endl;
        ss << "  platform_setpoint_roll: " << platform_setpoint_roll << std::endl;
        ss << "  platform_setpoint_pitch: " << platform_setpoint_pitch << std::endl;
        ss << "  platform_setpoint_yaw: " << platform_setpoint_yaw << std::endl;
        ss << "  effect_setpoint_x: " << effect_setpoint_x << std::endl;
        ss << "  effect_setpoint_y: " << effect_setpoint_y << std::endl;
        ss << "  effect_setpoint_z: " << effect_setpoint_z << std::endl;
        ss << "  effect_setpoint_roll: " << effect_setpoint_roll << std::endl;
        ss << "  effect_setpoint_pitch: " << effect_setpoint_pitch << std::endl;
        ss << "  effect_setpoint_yaw: " << effect_setpoint_yaw << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time_boot_ms;                  // offset: 0
        map << frame_count;                   // offset: 4
        map << motion_status;                 // offset: 8
        map << actuator1;                     // offset: 12
        map << actuator2;                     // offset: 16
        map << actuator3;                     // offset: 20
        map << actuator4;                     // offset: 24
        map << actuator5;                     // offset: 28
        map << actuator6;                     // offset: 32
        map << platform_setpoint_x;           // offset: 36
        map << platform_setpoint_y;           // offset: 40
        map << platform_setpoint_z;           // offset: 44
        map << platform_setpoint_roll;        // offset: 48
        map << platform_setpoint_pitch;       // offset: 52
        map << platform_setpoint_yaw;         // offset: 56
        map << effect_setpoint_x;             // offset: 60
        map << effect_setpoint_y;             // offset: 64
        map << effect_setpoint_z;             // offset: 68
        map << effect_setpoint_roll;          // offset: 72
        map << effect_setpoint_pitch;         // offset: 76
        map << effect_setpoint_yaw;           // offset: 80
        map << error_code;                    // offset: 84
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time_boot_ms;                  // offset: 0
        map >> frame_count;                   // offset: 4
        map >> motion_status;                 // offset: 8
        map >> actuator1;                     // offset: 12
        map >> actuator2;                     // offset: 16
        map >> actuator3;                     // offset: 20
        map >> actuator4;                     // offset: 24
        map >> actuator5;                     // offset: 28
        map >> actuator6;                     // offset: 32
        map >> platform_setpoint_x;           // offset: 36
        map >> platform_setpoint_y;           // offset: 40
        map >> platform_setpoint_z;           // offset: 44
        map >> platform_setpoint_roll;        // offset: 48
        map >> platform_setpoint_pitch;       // offset: 52
        map >> platform_setpoint_yaw;         // offset: 56
        map >> effect_setpoint_x;             // offset: 60
        map >> effect_setpoint_y;             // offset: 64
        map >> effect_setpoint_z;             // offset: 68
        map >> effect_setpoint_roll;          // offset: 72
        map >> effect_setpoint_pitch;         // offset: 76
        map >> effect_setpoint_yaw;           // offset: 80
        map >> error_code;                    // offset: 84
    }
};

} // namespace msg
} // namespace marsh
} // namespace mavlink
