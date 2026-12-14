// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_WEARABLE_UTILS_WEARABLELOGGING_H
#define HDE_WEARABLE_UTILS_WEARABLELOGGING_H

#include <Wearable/IWear/WearableFrame.h>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

/**
 * @brief Channel names and data layout shared by the wearable loggers.
 *
 * Each logged sample is the sensor status followed by the sensor values.
 */
namespace wearable::logging {

    /**
     * @brief Convert a sensor name to a valid MATLAB variable name.
     */
    std::string toMatlabChannelName(const std::string& sensorName);

    /**
     * @brief Convert a sensor name to a valid YARP port name.
     */
    std::string toYarpPortName(const std::string& sensorName);

    template <std::size_t N>
    void appendValues(const std::array<double, N>& value, std::vector<double>& out)
    {
        out.insert(out.end(), value.begin(), value.end());
    }

    void appendValues(double value, std::vector<double>& out);
    void appendValues(const std::vector<double>& value, std::vector<double>& out);
    void appendValues(const EmgValue& value, std::vector<double>& out);
    void appendValues(const ForceTorque6DValue& value, std::vector<double>& out);
    /// Position, then orientation.
    void appendValues(const PoseValue& value, std::vector<double>& out);
    /// Position, orientation, linear and angular velocity, linear and angular acceleration.
    void appendValues(const VirtualLinkKinValue& value, std::vector<double>& out);
    void appendValues(const VirtualJointKinValue& value, std::vector<double>& out);
    void appendValues(const VirtualSphericalJointKinValue& value, std::vector<double>& out);

    /**
     * @brief Pack a sample as logged: status, then values.
     */
    template <typename T>
    std::vector<double> packWithStatus(sensor::SensorStatus status, const T& value)
    {
        std::vector<double> out{static_cast<double>(status)};
        appendValues(value, out);
        return out;
    }

} // namespace wearable::logging

#endif // HDE_WEARABLE_UTILS_WEARABLELOGGING_H
