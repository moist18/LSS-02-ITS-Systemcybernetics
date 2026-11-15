// MESSAGE EYE_TRACKING_DATA support class

#pragma once

namespace mavlink {
namespace marsh {
namespace msg {

/**
 * @brief EYE_TRACKING_DATA message
 *
 * Data for tracking of pilot eye gaze. This is the primary message for MARSH_TYPE_EYE_TRACKER.
 */
struct EYE_TRACKING_DATA : mavlink::Message {
    static constexpr msgid_t MSG_ID = 52505;
    static constexpr size_t LENGTH = 50;
    static constexpr size_t MIN_LENGTH = 50;
    static constexpr uint8_t CRC_EXTRA = 215;
    static constexpr auto NAME = "EYE_TRACKING_DATA";


    uint64_t time_usec; /*< [us] Timestamp (time since system boot). */
    uint8_t sensor_id; /*<  Sensor ID, used for identifying the device and/or person tracked. Set to zero if unknown/unused. */
    float gaze_origin_x; /*< [m] X axis of gaze origin point, NaN if unknown. The reference system depends on specific application. */
    float gaze_origin_y; /*< [m] Y axis of gaze origin point, NaN if unknown. The reference system depends on specific application. */
    float gaze_origin_z; /*< [m] Z axis of gaze origin point, NaN if unknown. The reference system depends on specific application. */
    float gaze_direction_x; /*<  X axis of gaze direction vector, expected to be normalized to unit magnitude, NaN if unknown. The reference system should match origin point. */
    float gaze_direction_y; /*<  Y axis of gaze direction vector, expected to be normalized to unit magnitude, NaN if unknown. The reference system should match origin point. */
    float gaze_direction_z; /*<  Z axis of gaze direction vector, expected to be normalized to unit magnitude, NaN if unknown. The reference system should match origin point. */
    float video_gaze_x; /*<  Gaze focal point on video feed x value (normalized 0..1, 0 is left, 1 is right), NaN if unknown */
    float video_gaze_y; /*<  Gaze focal point on video feed y value (normalized 0..1, 0 is top, 1 is bottom), NaN if unknown */
    uint8_t surface_id; /*<  Identifier of surface for 2D gaze point, or an identified region when surface point is invalid. Set to zero if unknown/unused. */
    float surface_gaze_x; /*<  Gaze focal point on surface x value (normalized 0..1, 0 is left, 1 is right), NaN if unknown */
    float surface_gaze_y; /*<  Gaze focal point on surface y value (normalized 0..1, 0 is top, 1 is bottom), NaN if unknown */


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
        ss << "  time_usec: " << time_usec << std::endl;
        ss << "  sensor_id: " << +sensor_id << std::endl;
        ss << "  gaze_origin_x: " << gaze_origin_x << std::endl;
        ss << "  gaze_origin_y: " << gaze_origin_y << std::endl;
        ss << "  gaze_origin_z: " << gaze_origin_z << std::endl;
        ss << "  gaze_direction_x: " << gaze_direction_x << std::endl;
        ss << "  gaze_direction_y: " << gaze_direction_y << std::endl;
        ss << "  gaze_direction_z: " << gaze_direction_z << std::endl;
        ss << "  video_gaze_x: " << video_gaze_x << std::endl;
        ss << "  video_gaze_y: " << video_gaze_y << std::endl;
        ss << "  surface_id: " << +surface_id << std::endl;
        ss << "  surface_gaze_x: " << surface_gaze_x << std::endl;
        ss << "  surface_gaze_y: " << surface_gaze_y << std::endl;

        return ss.str();
    }

    inline void serialize(mavlink::MsgMap &map) const override
    {
        map.reset(MSG_ID, LENGTH);

        map << time_usec;                     // offset: 0
        map << gaze_origin_x;                 // offset: 8
        map << gaze_origin_y;                 // offset: 12
        map << gaze_origin_z;                 // offset: 16
        map << gaze_direction_x;              // offset: 20
        map << gaze_direction_y;              // offset: 24
        map << gaze_direction_z;              // offset: 28
        map << video_gaze_x;                  // offset: 32
        map << video_gaze_y;                  // offset: 36
        map << surface_gaze_x;                // offset: 40
        map << surface_gaze_y;                // offset: 44
        map << sensor_id;                     // offset: 48
        map << surface_id;                    // offset: 49
    }

    inline void deserialize(mavlink::MsgMap &map) override
    {
        map >> time_usec;                     // offset: 0
        map >> gaze_origin_x;                 // offset: 8
        map >> gaze_origin_y;                 // offset: 12
        map >> gaze_origin_z;                 // offset: 16
        map >> gaze_direction_x;              // offset: 20
        map >> gaze_direction_y;              // offset: 24
        map >> gaze_direction_z;              // offset: 28
        map >> video_gaze_x;                  // offset: 32
        map >> video_gaze_y;                  // offset: 36
        map >> surface_gaze_x;                // offset: 40
        map >> surface_gaze_y;                // offset: 44
        map >> sensor_id;                     // offset: 48
        map >> surface_id;                    // offset: 49
    }
};

} // namespace msg
} // namespace marsh
} // namespace mavlink
