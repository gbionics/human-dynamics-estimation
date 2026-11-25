// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "HumanState_nwc_yarp.h"

#include <hde/HumanStateObserverList.h>
#include <hde/human_state_utils/HumanStateUtils.h>
#include <trintrin/msgs/HumanState.h>

#include <yarp/os/Network.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Stamp.h>
#include <yarp/os/Time.h>

#include <ConnectionMonitor.h>

#include <iostream>
#include <mutex>

const std::string ClientName = "HumanState_nwc_yarp";
const std::string LogPrefix = ClientName + " :";
constexpr double LOG_PORT_DISCONNECTED_INTERVAL_S = 5.0;

using namespace hde::devices;

// ==============
// IMPL AND UTILS
// ==============

class HumanState_nwc_yarp::impl
{
public:
    std::mutex mtx;
    yarp::os::Network network;
    yarp::os::BufferedPort<trintrin::msgs::HumanState> inputPort;
    bool terminationCall = false;
    bool autoReconnect = false;
    std::string humanStateDataPortName;
    hde::ConnectionMonitor connectionMonitor;

    // Latest received bundle, guarded by mtx
    hde::HumanState humanState;
    // Sequence number used when the received message has no envelope
    std::size_t localSequenceNumber = 0;

    hde::HumanStateObserverList humanStateObservers;
};

// ====================
// IHUMANSTATE CLIENT
// ====================

HumanState_nwc_yarp::HumanState_nwc_yarp()
    : PeriodicThread(1)
    , pImpl{new impl()}
{}

HumanState_nwc_yarp::~HumanState_nwc_yarp() = default;

bool HumanState_nwc_yarp::open(yarp::os::Searchable& config)
{
    // ===============================
    // CHECK THE CONFIGURATION OPTIONS
    // ===============================

    // Data ports
    if (!(config.check("humanStateDataPort") && config.find("humanStateDataPort").isString())) {
        yError() << LogPrefix << "humanStateData option does not exist or it is not a list";
        return false;
    }

    // ===============================
    // PARSE THE CONFIGURATION OPTIONS
    // ===============================

    pImpl->humanStateDataPortName = config.find("humanStateDataPort").asString();
    pImpl->autoReconnect = config.check("autoReconnect", yarp::os::Value(false)).asBool();

    if (config.check("strictInput") && !config.find("strictInput").isBool()) {
        yError() << LogPrefix << "strictInput option is not a boolean";
        return false;
    }
    const bool strictInput = config.check("strictInput", yarp::os::Value(false)).asBool();
    yInfo() << LogPrefix << "strictInput:" << strictInput;

    hde::utils::human_state::ObserverDispatchConfig dispatchConfig;
    if (!hde::utils::human_state::parseObserverDispatchConfig(config, dispatchConfig, LogPrefix)
        || !pImpl->humanStateObservers.configure(dispatchConfig.dispatch,
                                                 dispatchConfig.queueSize)) {
        yError() << LogPrefix << "Failed to configure the observer dispatch";
        return false;
    }

    // Initialize the network
    // TODO: is this required in every DeviceDriver?
    pImpl->network = yarp::os::Network();
    if (!yarp::os::Network::initialized() || !yarp::os::Network::checkNetwork(5.0)) {
        yError() << LogPrefix << "YARP server wasn't found active.";
        return false;
    }

    // ==========================
    // CONFIGURE INPUT DATA PORTS
    // ==========================
    yDebug() << LogPrefix << "Configuring input data ports";

    pImpl->inputPort.setStrict(strictInput);
    pImpl->inputPort.useCallback(*this);
    if (!pImpl->inputPort.open("...")) {
        yError() << LogPrefix << "Failed to open port" << pImpl->humanStateDataPortName;
        return false;
    }

    if (pImpl->autoReconnect) {
        pImpl->inputPort.setReporter(pImpl->connectionMonitor);
    }

    // ================
    // OPEN INPUT PORTS
    // ================
    yDebug() << LogPrefix << "Opening input ports";


    if (!yarp::os::Network::connect(pImpl->humanStateDataPortName,
                                    pImpl->inputPort.getName())) {
        yError() << LogPrefix << "Failed to connect " << pImpl->humanStateDataPortName
                 << " with " << pImpl->inputPort.getName();
        return false;
    }

    // We use callbacks on the input ports, the loop is a no-op
    start();

    yDebug() << LogPrefix << "Opened correctly";
    return true;
}

void HumanState_nwc_yarp::threadRelease()
{}

bool HumanState_nwc_yarp::close()
{
    {
        std::lock_guard<std::mutex> lock(pImpl->mtx);
        pImpl->terminationCall = true;
    }
    pImpl->inputPort.interrupt();
    pImpl->inputPort.close();
    pImpl->humanStateObservers.clear();

    while(isRunning()) {
        stop();
    }

    return true;
}

void HumanState_nwc_yarp::run()
{
    if (pImpl->terminationCall) {
        return;
    }

    if (pImpl->autoReconnect && !pImpl->connectionMonitor.isConnected()) {
        yWarningThrottle(LOG_PORT_DISCONNECTED_INTERVAL_S)
            << LogPrefix << "Disconnected from" << pImpl->humanStateDataPortName
            << "- attempting to reconnect";
        yarp::os::Network::connect(pImpl->humanStateDataPortName,
                                   pImpl->inputPort.getName());
    }
}

void HumanState_nwc_yarp::onRead(trintrin::msgs::HumanState& humanStateData)
{
    hde::HumanState state;

    yarp::os::Stamp stamp;
    pImpl->inputPort.getEnvelope(stamp);
    if (!hde::utils::human_state::fromMessage(humanStateData, stamp, state)) {
        // Older servers do not send the envelope
        state.timestamp = yarp::os::Time::now();
        state.sequenceNumber = ++pImpl->localSequenceNumber;
    }

    {
        std::lock_guard<std::mutex> lock(pImpl->mtx);
        if (pImpl->terminationCall) {
            return;
        }
        pImpl->humanState = state;
    }

    pImpl->humanStateObservers.notify(state);
}

std::vector<std::string> HumanState_nwc_yarp::getJointNames() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.jointNames;
}

std::string HumanState_nwc_yarp::getBaseName() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.baseName;
}
size_t HumanState_nwc_yarp::getNumberOfJoints() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.jointPositions.size();
}

std::vector<double> HumanState_nwc_yarp::getJointPositions() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.jointPositions;
}

std::vector<double> HumanState_nwc_yarp::getJointVelocities() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.jointVelocities.value_or(std::vector<double>{});
}

std::array<double, 3> HumanState_nwc_yarp::getBasePosition() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.basePosition;
}

std::array<double, 4> HumanState_nwc_yarp::getBaseOrientation() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.baseOrientation;
}

std::array<double, 6> HumanState_nwc_yarp::getBaseVelocity() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.baseVelocity.value_or(std::array<double, 6>{});
}

std::array<double, 3> HumanState_nwc_yarp::getCoMPosition() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.comPosition.value_or(std::array<double, 3>{});
}

std::array<double, 3> HumanState_nwc_yarp::getCoMVelocity() const
{
    std::lock_guard<std::mutex> lock(pImpl->mtx);
    return pImpl->humanState.comVelocity.value_or(std::array<double, 3>{});
}

bool HumanState_nwc_yarp::registerHumanStateObserver(
    hde::interfaces::IHumanStateObserver& observer)
{
    return pImpl->humanStateObservers.add(observer);
}

bool HumanState_nwc_yarp::unregisterHumanStateObserver(
    hde::interfaces::IHumanStateObserver& observer)
{
    return pImpl->humanStateObservers.remove(observer);
}
