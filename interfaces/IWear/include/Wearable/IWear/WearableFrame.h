// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_IWEAR_WEARABLEFRAME_H
#define WEARABLE_IWEAR_WEARABLEFRAME_H

#include "Wearable/IWear/IWear.h"

#include <cstddef>
#include <vector>

namespace wearable {

    struct PoseValue
    {
        Quaternion orientation{1.0, 0.0, 0.0, 0.0};
        Vector3 position{};
    };

    struct ForceTorque6DValue
    {
        Vector3 force{};
        Vector3 torque{};
    };

    struct EmgValue
    {
        double value = 0.0;
        double normalization = 0.0;
    };

    struct VirtualLinkKinValue
    {
        Vector3 position{};
        Quaternion orientation{1.0, 0.0, 0.0, 0.0};
        Vector3 linearVelocity{};
        Vector3 angularVelocity{};
        Vector3 linearAcceleration{};
        Vector3 angularAcceleration{};
    };

    struct VirtualJointKinValue
    {
        double position = 0.0;
        double velocity = 0.0;
        double acceleration = 0.0;
    };

    struct VirtualSphericalJointKinValue
    {
        Vector3 angleAsRPY{};
        Vector3 velocity{};
        Vector3 acceleration{};
    };

    /**
     * @brief Layout shared by all per-sensor containers: one vector per sensor type.
     *
     * Element<T> is what is stored for each sensor with value type T,
     * e.g. SensorInfo and SensorSample.
     */
    template <template <typename> class Element>
    struct SensorLists
    {
        std::vector<Element<Vector3>> accelerometers;
        std::vector<Element<EmgValue>> emgSensors;
        std::vector<Element<Vector3>> force3DSensors;
        std::vector<Element<ForceTorque6DValue>> forceTorque6DSensors;
        std::vector<Element<Vector3>> freeBodyAccelerationSensors;
        std::vector<Element<Vector3>> gyroscopes;
        std::vector<Element<Vector3>> magnetometers;
        std::vector<Element<Quaternion>> orientationSensors;
        std::vector<Element<PoseValue>> poseSensors;
        std::vector<Element<Vector3>> positionSensors;
        std::vector<Element<std::vector<double>>> skinSensors;
        std::vector<Element<double>> temperatureSensors;
        std::vector<Element<Vector3>> torque3DSensors;
        std::vector<Element<VirtualLinkKinValue>> virtualLinkKinSensors;
        std::vector<Element<VirtualJointKinValue>> virtualJointKinSensors;
        std::vector<Element<VirtualSphericalJointKinValue>> virtualSphericalJointKinSensors;
    };

    /**
     * @brief Static information of a sensor.
     */
    template <typename T>
    struct SensorInfo
    {
        sensor::SensorName name;
    };

    /**
     * @brief Last received data of a sensor.
     *
     * The value is valid if status is Ok. The timestamp is the time of the last update: a sensor
     * that was not updated keeps its value and timestamp.
     */
    template <typename T>
    struct SensorSample
    {
        sensor::SensorStatus status = sensor::SensorStatus::WaitingForFirstRead;
        TimeStamp timestamp;
        T value{};
    };

    /**
     * @brief Names of the sensors, grouped by type, in the order used by WearableFrame.
     */
    struct WearableMetadata : SensorLists<SensorInfo>
    {};

    /**
     * @brief Data of all the sensors, in the order of WearableMetadata.
     */
    struct WearableFrame : SensorLists<SensorSample>
    {
        /// Time and sequence number of the publication of the frame.
        TimeStamp timestamp;
    };

    /// Pointer to one of the lists of a frame, e.g. &WearableFrame::virtualLinkKinSensors.
    template <typename T>
    using FrameList = std::vector<SensorSample<T>> SensorLists<SensorSample>::*;

    /**
     * @brief Call f(type, list) for each list of a SensorLists.
     */
    template <typename Lists, typename F>
    void forEachSensorList(Lists& lists, F&& f)
    {
        using T = sensor::SensorType;
        f(T::Accelerometer, lists.accelerometers);
        f(T::EmgSensor, lists.emgSensors);
        f(T::Force3DSensor, lists.force3DSensors);
        f(T::ForceTorque6DSensor, lists.forceTorque6DSensors);
        f(T::FreeBodyAccelerationSensor, lists.freeBodyAccelerationSensors);
        f(T::Gyroscope, lists.gyroscopes);
        f(T::Magnetometer, lists.magnetometers);
        f(T::OrientationSensor, lists.orientationSensors);
        f(T::PoseSensor, lists.poseSensors);
        f(T::PositionSensor, lists.positionSensors);
        f(T::SkinSensor, lists.skinSensors);
        f(T::TemperatureSensor, lists.temperatureSensors);
        f(T::Torque3DSensor, lists.torque3DSensors);
        f(T::VirtualLinkKinSensor, lists.virtualLinkKinSensors);
        f(T::VirtualJointKinSensor, lists.virtualJointKinSensors);
        f(T::VirtualSphericalJointKinSensor, lists.virtualSphericalJointKinSensors);
    }

    /**
     * @brief Call f(type, listA, listB) for each pair of corresponding lists of two SensorLists.
     */
    template <typename ListsA, typename ListsB, typename F>
    void forEachSensorList(ListsA& a, ListsB& b, F&& f)
    {
        using T = sensor::SensorType;
        f(T::Accelerometer, a.accelerometers, b.accelerometers);
        f(T::EmgSensor, a.emgSensors, b.emgSensors);
        f(T::Force3DSensor, a.force3DSensors, b.force3DSensors);
        f(T::ForceTorque6DSensor, a.forceTorque6DSensors, b.forceTorque6DSensors);
        f(T::FreeBodyAccelerationSensor,
          a.freeBodyAccelerationSensors,
          b.freeBodyAccelerationSensors);
        f(T::Gyroscope, a.gyroscopes, b.gyroscopes);
        f(T::Magnetometer, a.magnetometers, b.magnetometers);
        f(T::OrientationSensor, a.orientationSensors, b.orientationSensors);
        f(T::PoseSensor, a.poseSensors, b.poseSensors);
        f(T::PositionSensor, a.positionSensors, b.positionSensors);
        f(T::SkinSensor, a.skinSensors, b.skinSensors);
        f(T::TemperatureSensor, a.temperatureSensors, b.temperatureSensors);
        f(T::Torque3DSensor, a.torque3DSensors, b.torque3DSensors);
        f(T::VirtualLinkKinSensor, a.virtualLinkKinSensors, b.virtualLinkKinSensors);
        f(T::VirtualJointKinSensor, a.virtualJointKinSensors, b.virtualJointKinSensors);
        f(T::VirtualSphericalJointKinSensor,
          a.virtualSphericalJointKinSensors,
          b.virtualSphericalJointKinSensors);
    }

    /**
     * @brief Create a frame with the sensors of the metadata, all waiting for the first read.
     */
    inline WearableFrame makeFrame(const WearableMetadata& metadata)
    {
        WearableFrame frame;
        forEachSensorList(metadata, frame, [](sensor::SensorType, const auto& info, auto& samples) {
            samples.resize(info.size());
        });
        return frame;
    }

    /**
     * @brief Check whether a frame has the same number of sensors of the metadata, per type.
     */
    inline bool matches(const WearableMetadata& metadata, const WearableFrame& frame)
    {
        bool ok = true;
        forEachSensorList(metadata, frame, [&ok](sensor::SensorType, const auto& a, const auto& b) {
            ok = ok && a.size() == b.size();
        });
        return ok;
    }

} // namespace wearable

#endif // WEARABLE_IWEAR_WEARABLEFRAME_H
