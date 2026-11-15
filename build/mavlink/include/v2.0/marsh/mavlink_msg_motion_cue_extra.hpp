// MESSAGE MOTION_CUE_EXTRA support class

#pragma once

namespace mavlink {
namespace marsh {
namespace msg {

/**
 * @brief MOTION_CUE_EXTRA message
 *
 * These values are an extra cue that should be added to accelerations and rotations etc. resulting from aircraft state, with the resulting cue being the sum of the latest aircraft and extra values. An example use case would be a cockpit shaker.
 */
struct MOTION_CUE_EXTRA : mavlink::Message {
    static constexpr msgid_t MSG_ID = 52504;
    static constexpr size_t LENGTH = 28;
    static constexpr size_t MIN_LENGTH = 28;
    static constexpr uint8_t CRC_EXTRA = 177;
    static constexpr auto NAME = "MOTION_CUE_EXTRA";


    uint32_t time_boot_ms; /*< [ms] Timestamp (time since system boot). */
    float vel_roll; /*< [rad/s] Roll velocity, positive right. */
    float vel_pitch; /*< [rad/s] Pitch velocity, positive nose up. */
    float vel_yaw; /*< [rad/s] Yaw velocity, positive right. */
    float acc_x; /*< [m/s/s] X axis (surge) acceleration, positive forward. */
    float acc_y; /*< [m/s/s] Y axis (sway) acceleration, positive right. */
    float acc_z; /*< [m/s/s] Z axis (heave) acceleration, positive down. */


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
        ss << "  vel_roll: " << vel_roll << std::endl;
        ss << "  vel_pitch: " << vel_pitch << std::endl;
        ss << "  vel_yaw: " << vel_yaw << std::endl;
        ss << "  acc_x: " << acc_x << std::endl;
        ss << "  acc_y: " << acc_y << std::endl;
        ss << "  acc_z: " << acc_z << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time_boot_ms;                  // offset: 0
        map << vel_roll;                      // offset: 4
        map << vel_pitch;                     // offset: 8
        map << vel_yaw;                       // offset: 12
        map << acc_x;                         // offset: 16
        map << acc_y;                         // offset: 20
        map << acc_z;                         // offset: 24
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time_boot_ms;                  // offset: 0
        map >> vel_roll;                      // offset: 4
        map >> vel_pitch;                     // offset: 8
        map >> vel_yaw;                       // offset: 12
        map >> acc_x;                         // offset: 16
        map >> acc_y;                         // offset: 20
        map >> acc_z;                         // offset: 24
    }
};

} // namespace msg
} // namespace marsh
} // namespace mavlink
