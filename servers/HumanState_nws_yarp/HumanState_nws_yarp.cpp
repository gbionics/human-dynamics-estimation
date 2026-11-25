// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "HumanState_nws_yarp.h"
#include <hde/ScopedHumanStateObserverRegistration.h>
#include <hde/human_state_utils/HumanStateUtils.h>
#include <hde/interfaces/IHumanState.h>
#include <hde/interfaces/IHumanStateObservable.h>
#include <trintrin/msgs/HumanState.h>

#include <yarp/os/BufferedPort.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Stamp.h>
#include <yarp/os/Time.h>

const std::string DeviceName = "HumanState_nws_yarp";
const std::string LogPrefix = DeviceName + " :";
constexpr double DefaultPeriod = 0.01;

using namespace hde::servers;

enum class PublishMode
{
    Auto,
    Event,
    Polling
};

class HumanState_nws_yarp::impl
{
public:
    hde::interfaces::IHumanState* iHumanState = nullptr;
    hde::ScopedHumanStateObserverRegistration registration;
    yarp::os::BufferedPort<trintrin::msgs::HumanState> outputPort;

    bool periodConfigured = false;
    bool strictWrite = true;
    PublishMode publishMode = PublishMode::Auto;

    // Sequence number used when polling IHumanState
    std::size_t pollingSequenceNumber = 0;

    /**
     * @brief Publish a snapshot on the output port, with its timestamp in the envelope.
     * @param state The snapshot to publish.
     */
    void publish(const hde::HumanState& state);
};

void HumanState_nws_yarp::impl::publish(const hde::HumanState& state)
{
    yarp::os::Stamp stamp;
    hde::utils::human_state::toMessage(state, outputPort.prepare(), stamp);
    outputPort.setEnvelope(stamp);
    outputPort.write(strictWrite);
}

HumanState_nws_yarp::HumanState_nws_yarp()
    : PeriodicThread(DefaultPeriod)
    , pImpl{new impl()}
{}

HumanState_nws_yarp::~HumanState_nws_yarp() {}

bool HumanState_nws_yarp::open(yarp::os::Searchable& config)
{
    // ===============================
    // CHECK THE CONFIGURATION OPTIONS
    // ===============================

    if (!(config.check("period") && config.find("period").isFloat64())) {
        yInfo() << LogPrefix << "Using default period:" << DefaultPeriod << "s";
    }

    if (!(config.check("outputPort") && config.find("outputPort").isString())) {
        yError() << LogPrefix << "outputPort option not found or not valid";
        return false;
    }

    if (config.check("strictWrite") && !config.find("strictWrite").isBool()) {
        yError() << LogPrefix << "strictWrite option is not a boolean";
        return false;
    }

    const std::string publishMode =
        config.check("publishMode", yarp::os::Value(std::string("auto"))).asString();
    if (publishMode == "auto") {
        pImpl->publishMode = PublishMode::Auto;
    }
    else if (publishMode == "event") {
        pImpl->publishMode = PublishMode::Event;
    }
    else if (publishMode == "polling") {
        pImpl->publishMode = PublishMode::Polling;
    }
    else {
        yError() << LogPrefix << "publishMode must be one of \"auto\", \"event\" or \"polling\"";
        return false;
    }

    // ===============================
    // PARSE THE CONFIGURATION OPTIONS
    // ===============================

    double period = config.check("period", yarp::os::Value(DefaultPeriod)).asFloat64();
    pImpl->periodConfigured = config.check("period");
    pImpl->strictWrite = config.check("strictWrite", yarp::os::Value(true)).asBool();
    std::string outputPortName = config.find("outputPort").asString();

    yInfo() << LogPrefix << "publishMode:" << publishMode << "- strictWrite:" << pImpl->strictWrite;

    // =============
    // OPEN THE PORT
    // =============

    if (!pImpl->outputPort.open(outputPortName)) {
        yError() << LogPrefix << "Failed to open port" << outputPortName;
        return false;
    }

    // ================
    // SETUP THE THREAD
    // ================

    setPeriod(period);

    return true;
}

bool HumanState_nws_yarp::close()
{
    if (pImpl->registration.isRegistered()) {
        detach();
    }
    return true;
}

void HumanState_nws_yarp::run()
{
    hde::HumanState state = hde::utils::human_state::readHumanState(
        *pImpl->iHumanState, yarp::os::Time::now(), /*includeNames=*/true);
    state.sequenceNumber = ++pImpl->pollingSequenceNumber;
    pImpl->publish(state);
}

void HumanState_nws_yarp::onHumanState(const hde::HumanState& state)
{
    pImpl->publish(state);
}

bool HumanState_nws_yarp::attach(yarp::dev::PolyDriver* poly)
{
    if (!poly) {
        yError() << LogPrefix << "Passed PolyDriver is nullptr";
        return false;
    }

    if (pImpl->iHumanState || pImpl->registration.isRegistered()) {
        yError() << LogPrefix << "A PolyDriver is already attached";
        return false;
    }

    hde::interfaces::IHumanStateObservable* observable = nullptr;
    hde::interfaces::IHumanState* iHumanState = nullptr;
    hde::utils::human_state::viewHumanStateSource(poly, observable, iHumanState);

    const bool useEvents = pImpl->publishMode == PublishMode::Event
                           || (pImpl->publishMode == PublishMode::Auto && observable);

    if (useEvents) {
        if (!observable) {
            yError() << LogPrefix << "The PolyDriver does not implement IHumanStateObservable";
            return false;
        }
        if (!pImpl->registration.reset(*observable, *this)) {
            yError() << LogPrefix << "Failed to register to the IHumanStateObservable interface";
            return false;
        }
        yInfo() << LogPrefix << "Publishing the human state as soon as it is produced";
        if (pImpl->periodConfigured) {
            yWarning() << LogPrefix
                       << "The period option is ignored, the publishing rate is the producer rate";
        }
        return true;
    }

    if (!iHumanState) {
        yError() << LogPrefix << "The PolyDriver does not implement IHumanState";
        return false;
    }
    pImpl->iHumanState = iHumanState;

    yInfo() << LogPrefix << "Polling the IHumanState interface";

    // ===================
    // CHECK THE INTERFACE
    // ===================

    yInfo() << pImpl->iHumanState->getNumberOfJoints() << " "
            << pImpl->iHumanState->getJointNames().size();

    // std::vector<std::string> jointNames=pImpl->humanState->getJointNames();
    for (int i = 0; i < pImpl->iHumanState->getJointNames().size(); i++) {
        yInfo() << "Joint name (" << i << "): " << pImpl->iHumanState->getJointNames()[i];
    }

    while (pImpl->iHumanState->getNumberOfJoints() == 0
        || pImpl->iHumanState->getNumberOfJoints() != pImpl->iHumanState->getJointNames().size()) {
        yInfo() << LogPrefix << "IHumanState interface waiting for first data. Waiting...";
        yarp::os::Time::delay(5);
    }

    yDebug() << LogPrefix << "Read" << pImpl->iHumanState->getNumberOfJoints() << "joints";

    // ====
    // MISC
    // ====

    // Start the PeriodicThread loop
    if (!start()) {
        yError() << LogPrefix << "Failed to start the loop";
        return false;
    }

    return true;
}

void HumanState_nws_yarp::threadRelease() {}

bool HumanState_nws_yarp::detach()
{
    pImpl->registration.reset();

    while (isRunning()) {
        stop();
    }

    while (!pImpl->outputPort.isClosed()) {
        pImpl->outputPort.close();
    }
    pImpl->iHumanState = nullptr;

    return true;
}

bool HumanState_nws_yarp::attachAll(const yarp::dev::PolyDriverList& driverList)
{
    if (driverList.size() > 1) {
        yError() << LogPrefix << "This server accepts only one attached PolyDriver";
        return false;
    }

    const yarp::dev::PolyDriverDescriptor* driver = driverList[0];

    if (!driver) {
        yError() << LogPrefix << "Passed PolyDriverDescriptor is nullptr";
        return false;
    }

    return attach(driver->poly);
}

bool HumanState_nws_yarp::detachAll()
{
    return detach();
}
