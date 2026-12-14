// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_YARP_UTILS_WEARABLEYARPUTILS_H
#define HDE_YARP_UTILS_WEARABLEYARPUTILS_H

#include <Wearable/IWear/WearableFrame.h>
#include <Wearable/IWear/WearableFrameUtils.h>
#include <hde/event_utils/EventDelivery.h>

#include <yarp/os/Searchable.h>
#include <yarp/os/Stamp.h>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace trintrin::msgs {
    class WearableData;
} // namespace trintrin::msgs

namespace hde::yarp_utils {

    /**
     * @brief Result of updating a frame from a message.
     */
    enum class DecodeResult
    {
        Ok,
        /// The sensors of the message differ from the metadata.
        SensorsChanged
    };

    /**
     * @brief Parse the delivery options of a device.
     *
     * Options: deliveryMode ("blocking" or "non_blocking"), deliveryQueueSize (>= 1),
     * deliveryStopGracePeriod (seconds, >= 0).
     *
     * @param config The device configuration.
     * @param deliveryConfig Contains the defaults on input, the parsed settings on output.
     * @param logPrefix The prefix of the log messages.
     * @return False if an option is not valid.
     */
    bool parseDeliveryConfig(const yarp::os::Searchable& config,
                             hde::event_utils::DeliveryConfig& deliveryConfig,
                             const std::string& logPrefix);

    class WearableMessageEncoder;
    class WearableMessageDecoder;

    /**
     * @brief Get the timestamp of a message from its envelope.
     * @return False if the envelope is not valid.
     */
    bool timestampFromEnvelope(const yarp::os::Stamp& stamp, wearable::TimeStamp& timestamp);

} // namespace hde::yarp_utils

/**
 * @brief Converts frames to messages containing all their sensors.
 *
 * The maps of a message are filled once; when the same message object is encoded again, only the
 * statuses and values are overwritten, without allocations.
 */
class hde::yarp_utils::WearableMessageEncoder
{
public:
    /**
     * @param metadata The metadata of the frames. It must outlive the encoder.
     * @param producerName The producer name written in the messages.
     */
    WearableMessageEncoder(const wearable::WearableMetadata& metadata, std::string producerName);

    /**
     * @brief Convert a frame to a message and its envelope.
     * @param frame The frame, with the sensors of the metadata.
     * @param message The message to fill.
     * @param stamp Set to the frame timestamp and sequence number.
     */
    void encode(const wearable::WearableFrame& frame,
                trintrin::msgs::WearableData& message,
                yarp::os::Stamp& stamp) const;

private:
    const wearable::WearableMetadata& m_metadata;
    std::string m_producerName;
    // For each list, the metadata indices in the order of the message map
    std::array<std::vector<std::size_t>, wearable::NumberOfSensorLists> m_order;
};

/**
 * @brief Converts the messages of a producer to frames.
 *
 * The sensors are learnt from the first message: later messages must contain the same sensors.
 * Each sensor that is not waiting for the first read gets the timestamp of the message.
 */
class hde::yarp_utils::WearableMessageDecoder
{
public:
    /**
     * @brief Check whether the first message was decoded.
     */
    bool hasMetadata() const { return m_hasMetadata; }

    /**
     * @brief The sensors learnt from the first message, sorted by name per type.
     */
    const wearable::WearableMetadata& metadata() const { return m_metadata; }

    /**
     * @brief The last decoded frame.
     */
    const wearable::WearableFrame& frame() const { return m_frame; }

    /**
     * @brief Update the frame from a message.
     * @param message The message.
     * @param timestamp The timestamp of the message.
     * @return Ok, or SensorsChanged if the sensors differ from the first message; the frame is
     * updated only if Ok.
     */
    DecodeResult decode(const trintrin::msgs::WearableData& message,
                        const wearable::TimeStamp& timestamp);

private:
    bool m_hasMetadata = false;
    wearable::WearableMetadata m_metadata;
    wearable::WearableFrame m_frame;
};

#endif // HDE_YARP_UTILS_WEARABLEYARPUTILS_H
