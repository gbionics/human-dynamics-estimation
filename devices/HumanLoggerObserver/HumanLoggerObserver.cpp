// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "HumanLoggerObserver.h"

#include <hde/ScopedHumanStateObserverRegistration.h>
#include <hde/interfaces/IHumanStateObservable.h>

#include <robometry/BufferManager.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/LogStream.h>

#include <array>
#include <limits>
#include <string>
#include <vector>

const std::string DeviceName = "HumanLoggerObserver";
const std::string LogPrefix = DeviceName + " :";

namespace {
    constexpr double NotAvailable = std::numeric_limits<double>::quiet_NaN();
    constexpr std::array<double, 6> MissingArray6{
        NotAvailable, NotAvailable, NotAvailable, NotAvailable, NotAvailable, NotAvailable};
} // namespace

using namespace hde::devices;

class HumanLoggerObserver::impl
{
public:
    hde::ScopedHumanStateObserverRegistration registration;
    robometry::BufferConfig bufferConfig;
    robometry::BufferManager bufferManager;
    bool saveBufferManagerConfiguration = false;

    // Accessed only by the notifying thread, or after unregistering
    bool configured = false;
    bool configurationFailed = false;
    std::size_t numberOfJoints = 0;

    /**
     * @brief Load the buffer configuration from the device configuration.
     * @param config The device configuration.
     * @return True on success, false if a parameter is missing or not valid.
     */
    bool loadSettings(const yarp::os::Searchable& config);

    /**
     * @brief Create the channels and configure the buffer manager.
     * @param jointNames The names of the logged joints.
     * @return True on success, false otherwise.
     */
    bool configureBufferManager(const std::vector<std::string>& jointNames);

    /**
     * @brief Save the buffers if they are not saved automatically, and the configuration if
     * requested.
     * @return True on success, false otherwise.
     */
    bool save();
};

bool HumanLoggerObserver::impl::loadSettings(const yarp::os::Searchable& config)
{
    if (!(config.check("experimentName") && config.find("experimentName").isString())) {
        yError() << LogPrefix << "experimentName option not found or not valid";
        return false;
    }
    bufferConfig.filename = config.find("experimentName").asString();

    if (!(config.check("n_samples") && config.find("n_samples").isInt32())) {
        yError() << LogPrefix << "n_samples option not found or not valid";
        return false;
    }
    bufferConfig.n_samples = config.find("n_samples").asInt32();

    if (config.check("path") && config.find("path").isString()) {
        bufferConfig.path = config.find("path").asString();
    }

    bufferConfig.yarp_robot_name =
        config.check("yarp_robot_name", yarp::os::Value("human-gazebo")).asString();

    bufferConfig.save_periodically =
        config.check("save_periodically", yarp::os::Value(false)).asBool();
    if (bufferConfig.save_periodically) {
        if (!(config.check("save_period") && config.find("save_period").isFloat64())) {
            yError() << LogPrefix << "save_period option not found or not valid";
            return false;
        }
        bufferConfig.save_period = config.find("save_period").asFloat64();

        if (config.check("data_threshold") && config.find("data_threshold").isInt32()) {
            bufferConfig.data_threshold = config.find("data_threshold").asInt32();
        }
    }

    bufferConfig.auto_save = config.check("auto_save", yarp::os::Value(false)).asBool();
    bufferConfig.mat_file_version = matioCpp::FileVersion::MAT7_3;

    if (!(bufferConfig.auto_save || bufferConfig.save_periodically)) {
        yError() << LogPrefix
                 << "Both auto_save and save_periodically are false, nothing would be saved";
        return false;
    }

    saveBufferManagerConfiguration =
        config.check("saveBufferManagerConfiguration", yarp::os::Value(false)).asBool();

    return true;
}

bool HumanLoggerObserver::impl::configureBufferManager(const std::vector<std::string>& jointNames)
{
    numberOfJoints = jointNames.size();

    bool ok = bufferManager.addChannel({"human_state::base_position", {3, 1}});
    ok = ok && bufferManager.addChannel({"human_state::base_orientation", {4, 1}});
    ok = ok && bufferManager.addChannel({"human_state::base_velocity", {6, 1}});
    ok = ok
         && bufferManager.addChannel({"joints_state::positions", {numberOfJoints, 1}, jointNames});
    ok = ok
         && bufferManager.addChannel(
             {"joints_state::velocities", {numberOfJoints, 1}, jointNames});
    return ok && bufferManager.configure(bufferConfig);
}

bool HumanLoggerObserver::impl::save()
{
    if (!configured) {
        return true;
    }
    configured = false;

    if (!bufferConfig.auto_save) {
        bufferManager.saveToFile();
    }

    if (saveBufferManagerConfiguration) {
        const auto config = bufferManager.getBufferConfig();
        return bufferConfigToJson(
            config, config.path + "bufferConfig" + config.filename + ".json");
    }
    return true;
}

HumanLoggerObserver::HumanLoggerObserver()
    : pImpl{new impl()}
{}

HumanLoggerObserver::~HumanLoggerObserver()
{
    close();
}

bool HumanLoggerObserver::open(yarp::os::Searchable& config)
{
    return pImpl->loadSettings(config);
}

bool HumanLoggerObserver::close()
{
    // After unregistering no notification can run, so the buffers can be saved safely
    pImpl->registration.reset();
    return pImpl->save();
}

void HumanLoggerObserver::onHumanState(const hde::HumanState& state)
{
    if (pImpl->configurationFailed) {
        return;
    }

    if (!pImpl->configured) {
        if (!pImpl->configureBufferManager(state.jointNames)) {
            yError() << LogPrefix << "Failed to configure the buffer manager, nothing is logged";
            pImpl->configurationFailed = true;
            return;
        }
        pImpl->configured = true;
        yInfo() << LogPrefix << "Logging" << pImpl->numberOfJoints << "joints";
    }

    auto& buffer = pImpl->bufferManager;
    buffer.push_back(state.basePosition, state.timestamp, "human_state::base_position");
    buffer.push_back(state.baseOrientation, state.timestamp, "human_state::base_orientation");
    buffer.push_back(
        state.baseVelocity.value_or(MissingArray6), state.timestamp, "human_state::base_velocity");
    buffer.push_back(state.jointPositions, state.timestamp, "joints_state::positions");
    buffer.push_back(state.jointVelocities
                         ? *state.jointVelocities
                         : std::vector<double>(pImpl->numberOfJoints, NotAvailable),
                     state.timestamp,
                     "joints_state::velocities");
}

bool HumanLoggerObserver::attachAll(const yarp::dev::PolyDriverList& driverList)
{
    if (driverList.size() != 1) {
        yError() << LogPrefix << "This device accepts exactly one attached PolyDriver";
        return false;
    }

    if (pImpl->registration.isRegistered()) {
        yError() << LogPrefix << "A PolyDriver is already attached";
        return false;
    }

    yarp::dev::PolyDriver* poly = driverList[0] ? driverList[0]->poly : nullptr;
    if (!poly) {
        yError() << LogPrefix << "Passed PolyDriver is nullptr";
        return false;
    }

    hde::interfaces::IHumanStateObservable* observable = nullptr;
    if (!poly->view(observable) || !observable) {
        yError() << LogPrefix
                 << "Failed to view the IHumanStateObservable interface from the PolyDriver";
        return false;
    }

    if (!pImpl->registration.reset(*observable, *this)) {
        yError() << LogPrefix << "Failed to register to the IHumanStateObservable interface";
        return false;
    }

    return true;
}

bool HumanLoggerObserver::detachAll()
{
    pImpl->registration.reset();
    return true;
}
