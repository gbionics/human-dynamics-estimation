// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "IWear_observer_nwc_yarp.h"

#include <hde/wearable_utils/WearableFrameConsumer.h>
#include <hde/yarp_utils/WearableYarpUtils.h>
#include <trintrin/msgs/WearableData.h>

#include <yarp/os/BufferedPort.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Network.h>
#include <yarp/os/Stamp.h>
#include <yarp/os/Time.h>
#include <yarp/os/TypedReaderCallback.h>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>

namespace {
    constexpr char DeviceName[] = "IWear_observer_nwc_yarp";
    constexpr char LogPrefix[] = "IWear_observer_nwc_yarp :";
    constexpr double ReconnectPeriod = 1.0;
} // namespace

using namespace wearable;
using namespace wearable::clients;

class IWear_observer_nwc_yarp::Impl
    : public yarp::os::TypedReaderCallback<trintrin::msgs::WearableData>
{
public:
    std::string dataPortName;
    double startupTimeout = 10.0;
    bool autoReconnect = true;

    yarp::os::BufferedPort<trintrin::msgs::WearableData> inputPort;

    // Guards the metadata and the frame, and orders the notifications
    std::mutex mutex;
    std::condition_variable firstMessageReceived;
    hde::yarp_utils::WearableMessageDecoder decoder;
    std::size_t localSequenceNumber = 0;

    // Configured in open()
    WearableFrameDispatcher dispatcher{hde::event_utils::DeliveryConfig::makeBlocking()};

    void onRead(trintrin::msgs::WearableData& message) override
    {
        yarp::os::Stamp stamp;
        inputPort.getEnvelope(stamp);
        TimeStamp timestamp;
        if (!hde::yarp_utils::timestampFromEnvelope(stamp, timestamp)) {
            timestamp = {yarp::os::Time::now(), localSequenceNumber + 1};
        }
        ++localSequenceNumber;

        std::lock_guard<std::mutex> lock(mutex);
        const bool firstMessage = !decoder.hasMetadata();
        if (decoder.decode(message, timestamp) != hde::yarp_utils::DecodeResult::Ok) {
            yWarningThrottle(5.0) << LogPrefix
                                  << "Received sensors differ from the first message, ignored";
            return;
        }
        if (firstMessage) {
            firstMessageReceived.notify_all();
        }
        dispatcher.dispatch(decoder.frame());
    }
};

IWear_observer_nwc_yarp::IWear_observer_nwc_yarp()
    : PeriodicThread(ReconnectPeriod)
    , m_pImpl(std::make_unique<Impl>())
{}

IWear_observer_nwc_yarp::~IWear_observer_nwc_yarp()
{
    close();
}

bool IWear_observer_nwc_yarp::open(yarp::os::Searchable& config)
{
    if (!(config.check("dataPort") && config.find("dataPort").isString())) {
        yError() << LogPrefix << "dataPort option not found or not valid";
        return false;
    }
    m_pImpl->dataPortName = config.find("dataPort").asString();
    const std::string localPortName = config.check("localPort", yarp::os::Value("...")).asString();
    m_pImpl->startupTimeout = config.check("startupTimeout", yarp::os::Value(10.0)).asFloat64();
    m_pImpl->autoReconnect = config.check("autoReconnect", yarp::os::Value(true)).asBool();

    auto deliveryConfig = hde::event_utils::DeliveryConfig::makeBlocking();
    if (!hde::yarp_utils::parseDeliveryConfig(config, deliveryConfig, LogPrefix)
        || !m_pImpl->dispatcher.configure(deliveryConfig)) {
        yError() << LogPrefix << "Failed to configure the delivery";
        return false;
    }

    m_pImpl->inputPort.useCallback(*m_pImpl);
    if (!m_pImpl->inputPort.open(localPortName)) {
        yError() << LogPrefix << "Failed to open port" << localPortName;
        return false;
    }

    // Wait for the server and its first message
    const double deadline = yarp::os::Time::now() + m_pImpl->startupTimeout;
    while (!yarp::os::Network::connect(m_pImpl->dataPortName, m_pImpl->inputPort.getName())) {
        if (yarp::os::Time::now() > deadline) {
            yError() << LogPrefix << "Failed to connect to" << m_pImpl->dataPortName << "within"
                     << m_pImpl->startupTimeout << "s";
            close();
            return false;
        }
        yarp::os::Time::delay(0.1);
    }
    {
        std::unique_lock<std::mutex> lock(m_pImpl->mutex);
        const double remaining = std::max(deadline - yarp::os::Time::now(), 0.0);
        if (!m_pImpl->firstMessageReceived.wait_for(
                lock, std::chrono::duration<double>(remaining), [this] {
                    return m_pImpl->decoder.hasMetadata();
                })) {
            lock.unlock();
            yError() << LogPrefix << "No message received from" << m_pImpl->dataPortName << "within"
                     << m_pImpl->startupTimeout << "s";
            close();
            return false;
        }
    }

    if (m_pImpl->autoReconnect && !start()) {
        yError() << LogPrefix << "Failed to start the reconnection thread";
        close();
        return false;
    }
    return true;
}

bool IWear_observer_nwc_yarp::close()
{
    if (isRunning()) {
        stop();
    }
    m_pImpl->inputPort.interrupt();
    m_pImpl->inputPort.close();
    m_pImpl->dispatcher.stop();
    return true;
}

void IWear_observer_nwc_yarp::run()
{
    if (!yarp::os::Network::isConnected(m_pImpl->dataPortName, m_pImpl->inputPort.getName())) {
        yarp::os::Network::connect(m_pImpl->dataPortName, m_pImpl->inputPort.getName());
    }
}

const WearableMetadata& IWear_observer_nwc_yarp::getWearableMetadata() const
{
    return m_pImpl->decoder.metadata();
}

RegistrationResult IWear_observer_nwc_yarp::registerWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.registerObserver(observer);
}

RegistrationResult IWear_observer_nwc_yarp::unregisterWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.unregisterObserver(observer);
}
