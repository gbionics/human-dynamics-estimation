// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "HumanLoggerObserver.h"
#include "HumanLoggerUtils.h"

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
    saveBufferManagerConfiguration =
        config.check("saveBufferManagerConfiguration", yarp::os::Value(false)).asBool();
    return logger_utils::loadBufferConfig(config, bufferConfig, LogPrefix);
}

bool HumanLoggerObserver::impl::configureBufferManager(const std::vector<std::string>& jointNames)
{
    numberOfJoints = jointNames.size();
    return logger_utils::addHumanStateChannels(bufferManager, jointNames)
           && bufferManager.configure(bufferConfig);
}

bool HumanLoggerObserver::impl::save()
{
    if (!configured) {
        return true;
    }
    configured = false;
    return logger_utils::saveBuffers(
        bufferManager, bufferConfig.auto_save, saveBufferManagerConfiguration);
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
    buffer.push_back(state.basePosition, state.timestamp, logger_utils::BasePositionChannel);
    buffer.push_back(state.baseOrientation, state.timestamp, logger_utils::BaseOrientationChannel);
    buffer.push_back(
        state.baseVelocity.value_or(MissingArray6), state.timestamp, logger_utils::BaseVelocityChannel);
    buffer.push_back(state.jointPositions, state.timestamp, logger_utils::JointPositionsChannel);
    buffer.push_back(state.jointVelocities
                         ? *state.jointVelocities
                         : std::vector<double>(pImpl->numberOfJoints, NotAvailable),
                     state.timestamp,
                     logger_utils::JointVelocitiesChannel);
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
