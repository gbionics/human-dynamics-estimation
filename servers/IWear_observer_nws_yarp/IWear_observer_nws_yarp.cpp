// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "IWear_observer_nws_yarp.h"

#include <Wearable/IWear/IWear.h>
#include <Wearable/IWear/IWearObservable.h>
#include <hde/wearable_utils/WearableFrameConsumer.h>
#include <hde/yarp_utils/WearableYarpUtils.h>
#include <trintrin/msgs/WearableData.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Stamp.h>

#include <string>

namespace {
    constexpr char DeviceName[] = "IWear_observer_nws_yarp";
    constexpr char LogPrefix[] = "IWear_observer_nws_yarp :";
} // namespace

using namespace wearable;
using namespace wearable::servers;

class IWear_observer_nws_yarp::Impl
{
public:
    yarp::os::BufferedPort<trintrin::msgs::WearableData> outputPort;
    bool strictWrite = true;
    std::string producerName;
    hde::event_utils::DeliveryConfig deliveryConfig;

    std::unique_ptr<hde::yarp_utils::WearableMessageEncoder> encoder;
    std::unique_ptr<WearableFrameConsumer> consumer;

    void publish(const WearableFrame& frame)
    {
        yarp::os::Stamp stamp;
        encoder->encode(frame, outputPort.prepare(), stamp);
        outputPort.setEnvelope(stamp);
        outputPort.write(strictWrite);
    }
};

IWear_observer_nws_yarp::IWear_observer_nws_yarp()
    : m_pImpl(std::make_unique<Impl>())
{}

IWear_observer_nws_yarp::~IWear_observer_nws_yarp()
{
    close();
}

bool IWear_observer_nws_yarp::open(yarp::os::Searchable& config)
{
    if (!(config.check("outputPort") && config.find("outputPort").isString())) {
        yError() << LogPrefix << "outputPort option not found or not valid";
        return false;
    }
    if (config.check("strictWrite") && !config.find("strictWrite").isBool()) {
        yError() << LogPrefix << "strictWrite option is not a boolean";
        return false;
    }

    m_pImpl->strictWrite = config.check("strictWrite", yarp::os::Value(true)).asBool();
    m_pImpl->producerName = config.check("producerName", yarp::os::Value("")).asString();
    if (!hde::yarp_utils::parseDeliveryConfig(config, m_pImpl->deliveryConfig, LogPrefix)) {
        return false;
    }

    const std::string outputPortName = config.find("outputPort").asString();
    if (!m_pImpl->outputPort.open(outputPortName)) {
        yError() << LogPrefix << "Failed to open port" << outputPortName;
        return false;
    }
    return true;
}

bool IWear_observer_nws_yarp::close()
{
    detach();
    if (!m_pImpl->outputPort.isClosed()) {
        m_pImpl->outputPort.close();
    }
    return true;
}

bool IWear_observer_nws_yarp::attach(yarp::dev::PolyDriver* poly)
{
    if (!poly) {
        yError() << LogPrefix << "Passed PolyDriver is nullptr";
        return false;
    }
    if (m_pImpl->consumer) {
        yError() << LogPrefix << "A PolyDriver is already attached";
        return false;
    }

    IWearObservable* observable = nullptr;
    if (!poly->view(observable) || !observable) {
        yError() << LogPrefix << "Failed to view the IWearObservable interface from the PolyDriver";
        return false;
    }

    std::string producerName = m_pImpl->producerName;
    IWear* iWear = nullptr;
    if (producerName.empty() && poly->view(iWear) && iWear) {
        producerName = iWear->getWearableName();
    }

    m_pImpl->encoder = std::make_unique<hde::yarp_utils::WearableMessageEncoder>(
        observable->getWearableMetadata(), producerName);
    m_pImpl->consumer = std::make_unique<WearableFrameConsumer>(
        [this](const WearableFrame& frame) { m_pImpl->publish(frame); }, m_pImpl->deliveryConfig);
    if (m_pImpl->consumer->start(*observable) != RegistrationResult::Registered) {
        yError() << LogPrefix << "Failed to register to the IWearObservable interface";
        m_pImpl->consumer.reset();
        return false;
    }
    return true;
}

bool IWear_observer_nws_yarp::detach()
{
    if (m_pImpl->consumer) {
        m_pImpl->consumer->stop();
        m_pImpl->consumer.reset();
    }
    m_pImpl->encoder.reset();
    return true;
}

bool IWear_observer_nws_yarp::attachAll(const yarp::dev::PolyDriverList& driverList)
{
    if (driverList.size() != 1 || !driverList[0]) {
        yError() << LogPrefix << "This server accepts exactly one attached PolyDriver";
        return false;
    }
    return attach(driverList[0]->poly);
}

bool IWear_observer_nws_yarp::detachAll()
{
    return detach();
}
