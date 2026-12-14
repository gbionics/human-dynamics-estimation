// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include <hde/yarp_utils/WearableYarpUtils.h>

#include <trintrin/msgs/WearableData.h>

#include <yarp/os/LogStream.h>

#include <algorithm>
#include <limits>
#include <numeric>

using namespace wearable;
namespace msgs = trintrin::msgs;

namespace {

    // Calls f(metadataList, frameList, messageMap) for each sensor type
    template <typename Metadata, typename Frame, typename Message, typename F>
    void forEachMessageList(Metadata& metadata, Frame& frame, Message& message, F&& f)
    {
        f(metadata.accelerometers, frame.accelerometers, message.accelerometers);
        f(metadata.emgSensors, frame.emgSensors, message.emgSensors);
        f(metadata.force3DSensors, frame.force3DSensors, message.force3DSensors);
        f(metadata.forceTorque6DSensors, frame.forceTorque6DSensors, message.forceTorque6DSensors);
        f(metadata.freeBodyAccelerationSensors,
          frame.freeBodyAccelerationSensors,
          message.freeBodyAccelerationSensors);
        f(metadata.gyroscopes, frame.gyroscopes, message.gyroscopes);
        f(metadata.magnetometers, frame.magnetometers, message.magnetometers);
        f(metadata.orientationSensors, frame.orientationSensors, message.orientationSensors);
        f(metadata.poseSensors, frame.poseSensors, message.poseSensors);
        f(metadata.positionSensors, frame.positionSensors, message.positionSensors);
        f(metadata.skinSensors, frame.skinSensors, message.skinSensors);
        f(metadata.temperatureSensors, frame.temperatureSensors, message.temperatureSensors);
        f(metadata.torque3DSensors, frame.torque3DSensors, message.torque3DSensors);
        f(metadata.virtualLinkKinSensors,
          frame.virtualLinkKinSensors,
          message.virtualLinkKinSensors);
        f(metadata.virtualJointKinSensors,
          frame.virtualJointKinSensors,
          message.virtualJointKinSensors);
        f(metadata.virtualSphericalJointKinSensors,
          frame.virtualSphericalJointKinSensors,
          message.virtualSphericalJointKinSensors);
    }

    msgs::SensorStatus statusToMessage(sensor::SensorStatus status)
    {
        switch (status) {
            case sensor::SensorStatus::Error:
                return msgs::SensorStatus::ERROR;
            case sensor::SensorStatus::Ok:
                return msgs::SensorStatus::OK;
            case sensor::SensorStatus::Calibrating:
                return msgs::SensorStatus::CALIBRATING;
            case sensor::SensorStatus::Overflow:
                return msgs::SensorStatus::DATA_OVERFLOW;
            case sensor::SensorStatus::Timeout:
                return msgs::SensorStatus::TIMEOUT;
            case sensor::SensorStatus::WaitingForFirstRead:
                return msgs::SensorStatus::WAITING_FOR_FIRST_READ;
            default:
                return msgs::SensorStatus::UNKNOWN;
        }
    }

    sensor::SensorStatus statusFromMessage(msgs::SensorStatus status)
    {
        switch (status) {
            case msgs::SensorStatus::ERROR:
                return sensor::SensorStatus::Error;
            case msgs::SensorStatus::OK:
                return sensor::SensorStatus::Ok;
            case msgs::SensorStatus::CALIBRATING:
                return sensor::SensorStatus::Calibrating;
            case msgs::SensorStatus::DATA_OVERFLOW:
                return sensor::SensorStatus::Overflow;
            case msgs::SensorStatus::TIMEOUT:
                return sensor::SensorStatus::Timeout;
            case msgs::SensorStatus::WAITING_FOR_FIRST_READ:
                return sensor::SensorStatus::WaitingForFirstRead;
            default:
                return sensor::SensorStatus::Unknown;
        }
    }

    // Value conversions, in both directions

    void convert(const Vector3& in, msgs::VectorXYZ& out)
    {
        out = {in[0], in[1], in[2]};
    }
    void convert(const msgs::VectorXYZ& in, Vector3& out)
    {
        out = {in.x, in.y, in.z};
    }

    void convert(const Vector3& in, msgs::VectorRPY& out)
    {
        out = {in[0], in[1], in[2]};
    }
    void convert(const msgs::VectorRPY& in, Vector3& out)
    {
        out = {in.r, in.p, in.y};
    }

    void convert(const Quaternion& in, msgs::Quaternion& out)
    {
        out.w = in[0];
        out.imaginary = {in[1], in[2], in[3]};
    }
    void convert(const msgs::Quaternion& in, Quaternion& out)
    {
        out = {in.w, in.imaginary.x, in.imaginary.y, in.imaginary.z};
    }

    void convert(double in, double& out)
    {
        out = in;
    }
    void convert(const std::vector<double>& in, std::vector<double>& out)
    {
        out = in;
    }

    void convert(const EmgValue& in, msgs::EmgData& out)
    {
        out = {in.value, in.normalization};
    }
    void convert(const msgs::EmgData& in, EmgValue& out)
    {
        out = {in.value, in.normalization};
    }

    void convert(const ForceTorque6DValue& in, msgs::ForceTorque6DSensorData& out)
    {
        convert(in.force, out.force);
        convert(in.torque, out.torque);
    }
    void convert(const msgs::ForceTorque6DSensorData& in, ForceTorque6DValue& out)
    {
        convert(in.force, out.force);
        convert(in.torque, out.torque);
    }

    void convert(const PoseValue& in, msgs::PoseSensorData& out)
    {
        convert(in.orientation, out.orientation);
        convert(in.position, out.position);
    }
    void convert(const msgs::PoseSensorData& in, PoseValue& out)
    {
        convert(in.orientation, out.orientation);
        convert(in.position, out.position);
    }

    void convert(const VirtualLinkKinValue& in, msgs::VirtualLinkKinSensorData& out)
    {
        convert(in.orientation, out.orientation);
        convert(in.position, out.position);
        convert(in.linearVelocity, out.linearVelocity);
        convert(in.angularVelocity, out.angularVelocity);
        convert(in.linearAcceleration, out.linearAcceleration);
        convert(in.angularAcceleration, out.angularAcceleration);
    }
    void convert(const msgs::VirtualLinkKinSensorData& in, VirtualLinkKinValue& out)
    {
        convert(in.orientation, out.orientation);
        convert(in.position, out.position);
        convert(in.linearVelocity, out.linearVelocity);
        convert(in.angularVelocity, out.angularVelocity);
        convert(in.linearAcceleration, out.linearAcceleration);
        convert(in.angularAcceleration, out.angularAcceleration);
    }

    void convert(const VirtualJointKinValue& in, msgs::VirtualJointKinSensorData& out)
    {
        out = {in.position, in.velocity, in.acceleration};
    }
    void convert(const msgs::VirtualJointKinSensorData& in, VirtualJointKinValue& out)
    {
        out = {in.position, in.velocity, in.acceleration};
    }

    void convert(const VirtualSphericalJointKinValue& in,
                 msgs::VirtualSphericalJointKinSensorData& out)
    {
        convert(in.angleAsRPY, out.angle);
        convert(in.velocity, out.velocity);
        convert(in.acceleration, out.acceleration);
    }
    void convert(const msgs::VirtualSphericalJointKinSensorData& in,
                 VirtualSphericalJointKinValue& out)
    {
        convert(in.angle, out.angleAsRPY);
        convert(in.velocity, out.velocity);
        convert(in.acceleration, out.acceleration);
    }

} // namespace

namespace hde::yarp_utils {

    bool parseDeliveryConfig(const yarp::os::Searchable& config,
                             hde::event_utils::DeliveryConfig& deliveryConfig,
                             const std::string& logPrefix)
    {
        if (config.check("deliveryMode")) {
            const yarp::os::Value& value = config.find("deliveryMode");
            const std::string mode = value.isString() ? value.asString() : "";
            if (mode == "blocking") {
                deliveryConfig.mode = hde::event_utils::DeliveryMode::Blocking;
            }
            else if (mode == "non_blocking") {
                deliveryConfig.mode = hde::event_utils::DeliveryMode::NonBlocking;
            }
            else {
                yError() << logPrefix
                         << "deliveryMode must be either \"blocking\" or \"non_blocking\"";
                return false;
            }
        }

        if (config.check("deliveryQueueSize")) {
            const yarp::os::Value& value = config.find("deliveryQueueSize");
            if (!value.isInt32() || value.asInt32() < 1) {
                yError() << logPrefix << "deliveryQueueSize must be an integer greater than 0";
                return false;
            }
            deliveryConfig.queueSize = static_cast<std::size_t>(value.asInt32());
        }

        if (config.check("deliveryStopGracePeriod")) {
            const yarp::os::Value& value = config.find("deliveryStopGracePeriod");
            if (!value.isFloat64() || value.asFloat64() < 0) {
                yError() << logPrefix
                         << "deliveryStopGracePeriod must be a non-negative number of seconds";
                return false;
            }
            deliveryConfig.stopGracePeriod =
                std::chrono::milliseconds(static_cast<long long>(value.asFloat64() * 1000));
        }

        const bool blocking = deliveryConfig.mode == hde::event_utils::DeliveryMode::Blocking;
        yInfo() << logPrefix << "Delivery:" << (blocking ? "blocking" : "non_blocking")
                << "- queue size:" << deliveryConfig.queueSize
                << "- stop grace period:" << deliveryConfig.stopGracePeriod.count() << "ms";
        return true;
    }

    bool timestampFromEnvelope(const yarp::os::Stamp& stamp, TimeStamp& timestamp)
    {
        if (!stamp.isValid()) {
            return false;
        }
        timestamp.time = stamp.getTime();
        timestamp.sequenceNumber = static_cast<std::size_t>(stamp.getCount());
        return true;
    }

} // namespace hde::yarp_utils

using hde::yarp_utils::DecodeResult;
using hde::yarp_utils::WearableMessageDecoder;
using hde::yarp_utils::WearableMessageEncoder;

WearableMessageEncoder::WearableMessageEncoder(const WearableMetadata& metadata,
                                               std::string producerName)
    : m_metadata(metadata)
    , m_producerName(std::move(producerName))
{
    std::size_t k = 0;
    forEachSensorList(m_metadata, [this, &k](sensor::SensorType, const auto& infos) {
        auto& order = m_order[k++];
        order.resize(infos.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&infos](std::size_t a, std::size_t b) {
            return infos[a].name < infos[b].name;
        });
    });
}

void WearableMessageEncoder::encode(const WearableFrame& frame,
                                    msgs::WearableData& message,
                                    yarp::os::Stamp& stamp) const
{
    message.producerName = m_producerName;
    std::size_t k = 0;
    forEachMessageList(
        m_metadata, frame, message, [this, &k](const auto& infos, const auto& samples, auto& map) {
            const auto& order = m_order[k++];
            // Rebuild the map only if it was not filled by a previous encoding
            bool sameKeys = map.size() == order.size();
            if (sameKeys) {
                std::size_t i = 0;
                for (const auto& entry : map) {
                    sameKeys = sameKeys && entry.first == infos[order[i++]].name;
                }
            }
            if (!sameKeys) {
                map.clear();
                for (const auto index : order) {
                    map[infos[index].name].info.name = infos[index].name;
                }
            }
            std::size_t i = 0;
            for (auto& entry : map) {
                const auto& sample = samples[order[i++]];
                entry.second.info.status = statusToMessage(sample.status);
                convert(sample.value, entry.second.data);
            }
        });

    // yarp::os::Stamp holds a non-negative int counter
    const auto count =
        static_cast<int>(frame.timestamp.sequenceNumber
                         % (static_cast<std::size_t>(std::numeric_limits<int>::max()) + 1));
    stamp = yarp::os::Stamp(count, frame.timestamp.time);
}

DecodeResult WearableMessageDecoder::decode(const msgs::WearableData& message,
                                            const TimeStamp& timestamp)
{
    if (!m_hasMetadata) {
        m_metadata = {};
        forEachMessageList(m_metadata, m_frame, message, [](auto& infos, auto&, const auto& map) {
            for (const auto& entry : map) {
                infos.push_back({entry.first});
            }
        });
        m_frame = makeFrame(m_metadata);
        m_hasMetadata = true;
    }

    bool ok = true;
    forEachMessageList(
        m_metadata, m_frame, message, [&ok](const auto& infos, auto&, const auto& map) {
            if (map.size() != infos.size()) {
                ok = false;
                return;
            }
            std::size_t i = 0;
            for (const auto& entry : map) {
                ok = ok && entry.first == infos[i++].name;
            }
        });
    if (!ok) {
        return DecodeResult::SensorsChanged;
    }

    forEachMessageList(
        m_metadata, m_frame, message, [&timestamp](const auto&, auto& samples, const auto& map) {
            std::size_t i = 0;
            for (const auto& entry : map) {
                auto& sample = samples[i++];
                sample.status = statusFromMessage(entry.second.info.status);
                if (sample.status != sensor::SensorStatus::WaitingForFirstRead) {
                    convert(entry.second.data, sample.value);
                    sample.timestamp = timestamp;
                }
            }
        });
    m_frame.timestamp = timestamp;
    return DecodeResult::Ok;
}
