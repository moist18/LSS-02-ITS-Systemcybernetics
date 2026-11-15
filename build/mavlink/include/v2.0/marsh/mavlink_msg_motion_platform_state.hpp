// MESSAGE MOTION_PLATFORM_STATE support class

#pragma once

namespace mavlink {
namespace marsh {
namespace msg {

/**
 * @brief MOTION_PLATFORM_STATE message
 *
 * State report for motion platform used for moving the cockpit with the pilot for motion cueing. This is the primary message for MARSH_TYPE_MOTION_PLATFORM.
 */
struct MOTION_PLATFORM_STATE : mavlink::Message {
    static constexpr msgid_t MSG_ID = 52502;
    static constexpr size_t LENGTH = 78;
    static constexpr size_t MIN_LENGTH = 78;
    static constexpr uint8_t CRC_EXTRA = 88;
    static constexpr auto NAME = "MOTION_PLATFORM_STATE";


    uint32_t time_boot_ms; /*< [ms] Timestamp (time since system boot). */
    uint8_t health; /*<  Generic system health (error and warning) status. */
    uint8_t mode; /*<  Generic system operating mode. */
    float x; /*< [m] X axis (surge) position, positive forward. */
    float y; /*< [m] Y axis (sway) position, positive right. */
    float z; /*< [m] Z axis (heave) position, positive down. */
    float roll; /*< [rad] Roll position, positive right. */
    float pitch; /*< [rad] Pitch position, positive nose up. */
    float yaw; /*< [rad] Yaw position, positive right. */
    float vel_x; /*< [m/s] X axis (surge) velocity, positive forward. */
    float vel_y; /*< [m/s] Y axis (sway) velocity, positive right. */
    float vel_z; /*< [m/s] Z axis (heave) velocity, positive down. */
    float vel_roll; /*< [rad/s] Roll velocity, positive right. */
    float vel_pitch; /*< [rad/s] Pitch velocity, positive nose up. */
    float vel_yaw; /*< [rad/s] Yaw velocity, positive right. */
    float acc_x; /*< [m/s/s] X axis (surge) acceleration, positive forward. */
    float acc_y; /*< [m/s/s] Y axis (sway) acceleration, positive right. */
    float acc_z; /*< [m/s/s] Z axis (heave) acceleration, positive down. */
    float acc_roll; /*<  Roll acceleration, positive right. Unit rad/s/s, currently not part of mavschema.xsd */
    float acc_pitch; /*<  Pitch acceleration, positive nose up. Unit rad/s/s, currently not part of mavschema.xsd */
    float acc_yaw; /*<  Yaw acceleration, positive right. Unit rad/s/s, currently not part of mavschema.xsd */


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
        ss << "  health: " << +health << std::endl;
        ss << "  mode: " << +mode << std::endl;
        ss << "  x: " << x << std::endl;
        ss << "  y: " << y << std::endl;
        ss << "  z: " << z << std::endl;
        ss << "  roll: " << roll << std::endl;
        ss << "  pitch: " << pitch << std::endl;
        ss << "  yaw: " << yaw << std::endl;
        ss << "  vel_x: " << vel_x << std::endl;
        ss << "  vel_y: " << vel_y << std::endl;
        ss << "  vel_z: " << vel_z << std::endl;
        ss << "  vel_roll: " << vel_roll << std::endl;
        ss << "  vel_pitch: " << vel_pitch << std::endl;
        ss << "  vel_yaw: " << vel_yaw << std::endl;
        ss << "  acc_x: " << acc_x << std::endl;
        ss << "  acc_y: " << acc_y << std::endl;
        ss << "  acc_z: " << acc_z << std::endl;
        ss << "  acc_roll: " << acc_roll << std::endl;
        ss << "  acc_pitch: " << acc_pitch << std::endl;
        ss << "  acc_yaw: " << acc_yaw << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time_boot_ms;                  // offset: 0
        map << x;                             // offset: 4
        map << y;                             // offset: 8
        map << z;                             // offset: 12
        map << roll;                          // offset: 16
        map << pitch;                         // offset: 20
        map << yaw;                           // offset: 24
        map << vel_x;                         // offset: 28
        map << vel_y;                         // offset: 32
        map << vel_z;                         // offset: 36
        map << vel_roll;                      // offset: 40
        map << vel_pitch;                     // offset: 44
        map << vel_yaw;                       // offset: 48
        map << acc_x;                         // offset: 52
        map << acc_y;                         // offset: 56
        map << acc_z;                         // offset: 60
        map << acc_roll;                      // offset: 64
        map << acc_pitch;                     // offset: 68
        map << acc_yaw;                       // offset: 72
        map << health;                        // offset: 76
        map << mode;                          // offset: 77
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time_boot_ms;                  // offset: 0
        map >> x;                             // offset: 4
        map >> y;                             // offset: 8
        map >> z;                             // offset: 12
        map >> roll;                          // offset: 16
        map >> pitch;                         // offset: 20
        map >> yaw;                           // offset: 24
        map >> vel_x;                         // offset: 28
        map >> vel_y;                         // offset: 32
        map >> vel_z;                         // offset: 36
        map >> vel_roll;                      // offset: 40
        map >> vel_pitch;                     // offset: 44
        map >> vel_yaw;                       // offset: 48
        map >> acc_x;                         // offset: 52
        map >> acc_y;                         // offset: 56
        map >> acc_z;                         // offset: 60
        map >> acc_roll;                      // offset: 64
        map >> acc_pitch;                     // offset: 68
        map >> acc_yaw;                       // offset: 72
        map >> health;                        // offset: 76
        map >> mode;                          // offset: 77
    }
};

} // namespace msg
} // namespace marsh
} // namespace mavlink
