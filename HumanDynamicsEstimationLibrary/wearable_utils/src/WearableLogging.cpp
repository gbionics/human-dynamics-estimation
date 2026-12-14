// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include <hde/wearable_utils/WearableLogging.h>

#include <algorithm>

namespace {
    std::vector<std::string> split(const std::string& s, const std::string& delimiter)
    {
        std::size_t posStart = 0;
        std::size_t posEnd = 0;
        std::vector<std::string> result;
        while ((posEnd = s.find(delimiter, posStart)) != std::string::npos) {
            result.push_back(s.substr(posStart, posEnd - posStart));
            posStart = posEnd + delimiter.length();
        }
        result.push_back(s.substr(posStart));
        return result;
    }

    std::string getValidName(const std::string& sensorName, char c)
    {
        std::string name{sensorName};
        for (const char special : {'#', '@', '/', '(', ')'}) {
            std::replace(name.begin(), name.end(), special, c);
        }

        std::string validName;
        for (const auto& str : split(name, wearable::Separator)) {
            validName = validName.empty() ? str : validName + c + str;
        }
        return validName;
    }
} // namespace

namespace wearable::logging {

    std::string toMatlabChannelName(const std::string& sensorName)
    {
        return getValidName(sensorName, '_');
    }

    std::string toYarpPortName(const std::string& sensorName)
    {
        return '/' + getValidName(sensorName, '/');
    }

    void appendValues(double value, std::vector<double>& out)
    {
        out.push_back(value);
    }

    void appendValues(const std::vector<double>& value, std::vector<double>& out)
    {
        out.insert(out.end(), value.begin(), value.end());
    }

    void appendValues(const EmgValue& value, std::vector<double>& out)
    {
        out.push_back(value.value);
        out.push_back(value.normalization);
    }

    void appendValues(const ForceTorque6DValue& value, std::vector<double>& out)
    {
        appendValues(value.force, out);
        appendValues(value.torque, out);
    }

    void appendValues(const PoseValue& value, std::vector<double>& out)
    {
        appendValues(value.position, out);
        appendValues(value.orientation, out);
    }

    void appendValues(const VirtualLinkKinValue& value, std::vector<double>& out)
    {
        appendValues(value.position, out);
        appendValues(value.orientation, out);
        appendValues(value.linearVelocity, out);
        appendValues(value.angularVelocity, out);
        appendValues(value.linearAcceleration, out);
        appendValues(value.angularAcceleration, out);
    }

    void appendValues(const VirtualJointKinValue& value, std::vector<double>& out)
    {
        out.push_back(value.position);
        out.push_back(value.velocity);
        out.push_back(value.acceleration);
    }

    void appendValues(const VirtualSphericalJointKinValue& value, std::vector<double>& out)
    {
        appendValues(value.angleAsRPY, out);
        appendValues(value.velocity, out);
        appendValues(value.acceleration, out);
    }

} // namespace wearable::logging
