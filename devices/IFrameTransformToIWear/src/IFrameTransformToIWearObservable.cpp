// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "IFrameTransformToIWearObservable.h"

#include <hde/wearable_utils/WearableFrameConsumer.h>
#include <hde/yarp_utils/WearableYarpUtils.h>

#include <yarp/os/LogStream.h>
#include <yarp/os/Time.h>

namespace {
    constexpr char LogPrefix[] = "IFrameTransformToIWearObservable :";
    constexpr double DefaultPeriod = 0.01;
} // namespace

using namespace wearable;
using namespace wearable::devices;

class IFrameTransformToIWearObservable::Impl
{
public:
    WearableMetadata metadata;
    WearableFrame frame;
    VectorOfSensorPtr<const sensor::IPoseSensor> poseSensors;
    std::size_t sequenceNumber = 0;
    // Configured in open()
    WearableFrameDispatcher dispatcher{hde::event_utils::DeliveryConfig::makeBlocking()};
};

IFrameTransformToIWearObservable::IFrameTransformToIWearObservable()
    : PeriodicThread(DefaultPeriod)
    , m_pImpl(std::make_unique<Impl>())
{}

IFrameTransformToIWearObservable::~IFrameTransformToIWearObservable()
{
    close();
}

bool IFrameTransformToIWearObservable::open(yarp::os::Searchable& config)
{
    setPeriod(config.check("period", yarp::os::Value(DefaultPeriod)).asFloat64());

    auto deliveryConfig = hde::event_utils::DeliveryConfig::makeNonBlocking(
        1, hde::event_utils::DeliveryConfig::NoStopGracePeriod);
    if (!hde::yarp_utils::parseDeliveryConfig(config, deliveryConfig, LogPrefix)
        || !m_pImpl->dispatcher.configure(deliveryConfig)) {
        yError() << LogPrefix << "Failed to configure the delivery";
        return false;
    }
    return IFrameTransformToIWear::open(config);
}

bool IFrameTransformToIWearObservable::close()
{
    detach();
    m_pImpl->dispatcher.stop();
    return IFrameTransformToIWear::close();
}

bool IFrameTransformToIWearObservable::attach(yarp::dev::PolyDriver* poly)
{
    if (isRunning()) {
        yError() << LogPrefix << "Already attached";
        return false;
    }
    if (!IFrameTransformToIWear::attach(poly)) {
        return false;
    }

    m_pImpl->poseSensors = getPoseSensors();
    m_pImpl->metadata = {};
    for (const auto& sensor : m_pImpl->poseSensors) {
        m_pImpl->metadata.poseSensors.push_back({sensor->getSensorName()});
    }
    m_pImpl->frame = makeFrame(m_pImpl->metadata);

    if (!start()) {
        yError() << LogPrefix << "Failed to start the frame publication thread";
        return false;
    }
    return true;
}

bool IFrameTransformToIWearObservable::detach()
{
    if (isRunning()) {
        stop();
    }
    return IFrameTransformToIWear::detach();
}

void IFrameTransformToIWearObservable::run()
{
    if (!m_pImpl->dispatcher.hasObservers()) {
        return;
    }

    const TimeStamp timestamp{yarp::os::Time::now(), ++m_pImpl->sequenceNumber};
    auto& samples = m_pImpl->frame.poseSensors;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        auto& sample = samples[i];
        if (m_pImpl->poseSensors[i]->getPose(sample.value.orientation, sample.value.position)) {
            sample.status = sensor::SensorStatus::Ok;
            sample.timestamp = timestamp;
        }
        else {
            sample.status = sensor::SensorStatus::Error;
        }
    }
    m_pImpl->frame.timestamp = timestamp;
    m_pImpl->dispatcher.dispatch(m_pImpl->frame);
}

const WearableMetadata& IFrameTransformToIWearObservable::getWearableMetadata() const
{
    return m_pImpl->metadata;
}

RegistrationResult IFrameTransformToIWearObservable::registerWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.registerObserver(observer);
}

RegistrationResult IFrameTransformToIWearObservable::unregisterWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.unregisterObserver(observer);
}
