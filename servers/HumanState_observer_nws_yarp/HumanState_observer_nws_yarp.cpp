// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "HumanState_observer_nws_yarp.h"

#include <hde/ScopedHumanStateObserverRegistration.h>
#include <hde/interfaces/IHumanStateObservable.h>
#include <hde/yarp_utils/HumanStateYarpUtils.h>
#include <trintrin/msgs/HumanState.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Stamp.h>

const std::string DeviceName = "HumanState_observer_nws_yarp";
const std::string LogPrefix = DeviceName + " :";

using namespace hde::servers;

class HumanState_observer_nws_yarp::impl
{
public:
    hde::ScopedHumanStateObserverRegistration registration;
    yarp::os::BufferedPort<trintrin::msgs::HumanState> outputPort;
    bool strictWrite = true;
};

HumanState_observer_nws_yarp::HumanState_observer_nws_yarp()
    : pImpl{new impl()}
{}

HumanState_observer_nws_yarp::~HumanState_observer_nws_yarp()
{
    close();
}

bool HumanState_observer_nws_yarp::open(yarp::os::Searchable& config)
{
    if (!(config.check("outputPort") && config.find("outputPort").isString())) {
        yError() << LogPrefix << "outputPort option not found or not valid";
        return false;
    }

    if (config.check("strictWrite") && !config.find("strictWrite").isBool()) {
        yError() << LogPrefix << "strictWrite option is not a boolean";
        return false;
    }

    const std::string outputPortName = config.find("outputPort").asString();
    pImpl->strictWrite = config.check("strictWrite", yarp::os::Value(true)).asBool();
    yInfo() << LogPrefix << "strictWrite:" << pImpl->strictWrite;

    if (!pImpl->outputPort.open(outputPortName)) {
        yError() << LogPrefix << "Failed to open port" << outputPortName;
        return false;
    }

    return true;
}

bool HumanState_observer_nws_yarp::close()
{
    detach();
    if (!pImpl->outputPort.isClosed()) {
        pImpl->outputPort.close();
    }
    return true;
}

void HumanState_observer_nws_yarp::onHumanState(const hde::HumanState& state)
{
    yarp::os::Stamp stamp;
    hde::yarp_utils::toMessage(state, pImpl->outputPort.prepare(), stamp);
    pImpl->outputPort.setEnvelope(stamp);
    pImpl->outputPort.write(pImpl->strictWrite);
}

bool HumanState_observer_nws_yarp::attach(yarp::dev::PolyDriver* poly)
{
    if (!poly) {
        yError() << LogPrefix << "Passed PolyDriver is nullptr";
        return false;
    }

    if (pImpl->registration.isRegistered()) {
        yError() << LogPrefix << "A PolyDriver is already attached";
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

bool HumanState_observer_nws_yarp::detach()
{
    pImpl->registration.reset();
    return true;
}

bool HumanState_observer_nws_yarp::attachAll(const yarp::dev::PolyDriverList& driverList)
{
    if (driverList.size() != 1) {
        yError() << LogPrefix << "This server accepts exactly one attached PolyDriver";
        return false;
    }

    const yarp::dev::PolyDriverDescriptor* driver = driverList[0];
    if (!driver) {
        yError() << LogPrefix << "Passed PolyDriverDescriptor is nullptr";
        return false;
    }

    return attach(driver->poly);
}

bool HumanState_observer_nws_yarp::detachAll()
{
    return detach();
}
