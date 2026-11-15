// MESSAGE GLOBAL_POSITION support class

#pragma once

namespace mavlink {
namespace development {
namespace msg {

/**
 * @brief GLOBAL_POSITION message
 *
 * Global position measurement or estimate.
 */
struct GLOBAL_POSITION : mavlink::Message {
    static constexpr msgid_t MSG_ID = 296;
    static constexpr size_t LENGTH = 35;
    static constexpr size_t MIN_LENGTH = 35;
    static constexpr uint8_t CRC_EXTRA = 50;
    static constexpr auto NAME = "GLOBAL_POSITION";


    uint8_t id; /*<  Sensor ID */
    uint64_t time_usec; /*< [us] Timestamp (UNIX Epoch time or time since system boot). The receiving end can infer timestamp format (since 1.1.1970 or since system boot) by checking for the magnitude of the number. */
    uint8_t source; /*<  Source of position/estimate (such as GNSS, estimator, etc.) */
    uint8_t flags; /*<  Status flags */
    int32_t lat; /*< [degE7] Latitude (WGS84) */
    int32_t lon; /*< [degE7] Longitude (WGS84) */
    float alt; /*< [m] Altitude (MSL - position-system specific value) */
    float alt_ellipsoid; /*< [m] Altitude (WGS84 elipsoid) */
    float eph; /*< [m] Standard deviation of horizontal position error */
    float epv; /*< [m] Standard deviation of vertical position error */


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
        ss << "  id: " << +id << std::endl;
        ss << "  time_usec: " << time_usec << std::endl;
        ss << "  source: " << +source << std::endl;
        ss << "  flags: " << +flags << std::endl;
        ss << "  lat: " << lat << std::endl;
        ss << "  lon: " << lon << std::endl;
        ss << "  alt: " << alt << std::endl;
        ss << "  alt_ellipsoid: " << alt_ellipsoid << std::endl;
        ss << "  eph: " << eph << std::endl;
        ss << "  epv: " << epv << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time_usec;                     // offset: 0
        map << lat;                           // offset: 8
        map << lon;                           // offset: 12
        map << alt;                           // offset: 16
        map << alt_ellipsoid;                 // offset: 20
        map << eph;                           // offset: 24
        map << epv;                           // offset: 28
        map << id;                            // offset: 32
        map << source;                        // offset: 33
        map << flags;                         // offset: 34
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time_usec;                     // offset: 0
        map >> lat;                           // offset: 8
        map >> lon;                           // offset: 12
        map >> alt;                           // offset: 16
        map >> alt_ellipsoid;                 // offset: 20
        map >> eph;                           // offset: 24
        map >> epv;                           // offset: 28
        map >> id;                            // offset: 32
        map >> source;                        // offset: 33
        map >> flags;                         // offset: 34
    }
};

} // namespace msg
} // namespace development
} // namespace mavlink
