// MESSAGE CONTROL_LOADING_AXIS support class

#pragma once

namespace mavlink {
namespace marsh {
namespace msg {

/**
 * @brief CONTROL_LOADING_AXIS message
 *
 * Send data about a control axis from a control loading system. This is the primary message for logging data from MARSH_TYPE_CONTROL_LOADING.
 */
struct CONTROL_LOADING_AXIS : mavlink::Message {
    static constexpr msgid_t MSG_ID = 52501;
    static constexpr size_t LENGTH = 17;
    static constexpr size_t MIN_LENGTH = 17;
    static constexpr uint8_t CRC_EXTRA = 240;
    static constexpr auto NAME = "CONTROL_LOADING_AXIS";


    uint32_t time_boot_ms; /*< [ms] Timestamp (time since system boot). */
    uint8_t axis; /*<  Control axis on which the measurements were taken. */
    float position; /*< [deg] Axis position */
    float velocity; /*< [deg/s] Axis velocity */
    float force; /*<  Force applied in the pilot in the direction of movement axis (not gripping force), measured at the position of pilot's third finger (ring). Unit N (Newton), currently not part of mavschema.xsd */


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
        ss << "  axis: " << +axis << std::endl;
        ss << "  position: " << position << std::endl;
        ss << "  velocity: " << velocity << std::endl;
        ss << "  force: " << force << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time_boot_ms;                  // offset: 0
        map << position;                      // offset: 4
        map << velocity;                      // offset: 8
        map << force;                         // offset: 12
        map << axis;                          // offset: 16
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time_boot_ms;                  // offset: 0
        map >> position;                      // offset: 4
        map >> velocity;                      // offset: 8
        map >> force;                         // offset: 12
        map >> axis;                          // offset: 16
    }
};

} // namespace msg
} // namespace marsh
} // namespace mavlink
