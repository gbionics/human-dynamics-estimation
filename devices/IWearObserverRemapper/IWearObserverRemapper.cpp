// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "IWearObserverRemapper.h"

#include <Wearable/IWear/WearableFrameUtils.h>
#include <hde/wearable_utils/IWearObservableAdapter.h>
#include <hde/wearable_utils/WearableFrameConsumer.h>
#include <hde/yarp_utils/WearableYarpUtils.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Time.h>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <vector>

namespace {
    constexpr char DeviceName[] = "IWearObserverRemapper";
    constexpr char LogPrefix[] = "IWearObserverRemapper :";
} // namespace

using namespace wearable;
using namespace wearable::devices;

class IWearObserverRemapper::Impl
{
public:
    std::string wearableName;
    double startupTimeout = 10.0;
    double pollingPeriod = 0.01;

    std::vector<std::string> inputNames;
    std::vector<std::unique_ptr<IWearObservableAdapter>> adapters;
    std::vector<std::unique_ptr<WearableFrameConsumer>> consumers;

    // Guards the merger, the sequence number and the stamp, and orders the notifications
    std::mutex mutex;
    std::condition_variable inputsReceived;
    WearableFrameMerger merger;
    std::size_t sequenceNumber = 0;
    yarp::os::Stamp lastStamp;
    bool attached = false;

    // Configured in open()
    WearableFrameDispatcher dispatcher{hde::event_utils::DeliveryConfig::makeBlocking()};

    void stopInputs()
    {
        for (auto& consumer : consumers) {
            consumer->stop();
        }
        consumers.clear();
        for (auto& adapter : adapters) {
            adapter->stop();
        }
        adapters.clear();
        inputNames.clear();
    }
};

IWearObserverRemapper::IWearObserverRemapper()
    : PeriodicThread(0.01)
    , m_pImpl(std::make_unique<Impl>())
{}

IWearObserverRemapper::~IWearObserverRemapper()
{
    close();
}

bool IWearObserverRemapper::open(yarp::os::Searchable& config)
{
    m_pImpl->wearableName =
        config.check("wearableName", yarp::os::Value(std::string(DeviceName))).asString();
    m_pImpl->startupTimeout = config.check("startupTimeout", yarp::os::Value(10.0)).asFloat64();
    m_pImpl->pollingPeriod = config.check("pollingPeriod", yarp::os::Value(0.01)).asFloat64();

    auto deliveryConfig = hde::event_utils::DeliveryConfig::makeBlocking();
    if (!hde::yarp_utils::parseDeliveryConfig(config, deliveryConfig, LogPrefix)
        || !m_pImpl->dispatcher.configure(deliveryConfig)) {
        yError() << LogPrefix << "Failed to configure the delivery";
        return false;
    }
    return true;
}

bool IWearObserverRemapper::close()
{
    detachAll();
    m_pImpl->dispatcher.stop();
    return true;
}

bool IWearObserverRemapper::attachAll(const yarp::dev::PolyDriverList& driverList)
{
    if (m_pImpl->attached) {
        yError() << LogPrefix << "Already attached";
        return false;
    }

    // Collect the inputs
    std::vector<IWearObservable*> inputs;
    for (int i = 0; i < driverList.size(); ++i) {
        yarp::dev::PolyDriver* poly = driverList[i] ? driverList[i]->poly : nullptr;
        const std::string key = driverList[i] ? driverList[i]->key : "";
        if (!poly) {
            yError() << LogPrefix << "Passed PolyDriver is nullptr";
            m_pImpl->stopInputs();
            return false;
        }

        IWearObservable* observable = nullptr;
        IWear* iWear = nullptr;
        if (poly->view(observable) && observable) {
            yInfo() << LogPrefix << key << "is observed";
        }
        else if (poly->view(iWear) && iWear) {
            auto adapter = std::make_unique<IWearObservableAdapter>(
                *iWear,
                [] { return yarp::os::Time::now(); },
                hde::event_utils::DeliveryConfig::makeBlocking());
            const auto result =
                adapter->start(std::chrono::duration<double>(m_pImpl->startupTimeout));
            if (result != IWearObservableAdapter::StartResult::Started) {
                if (result == IWearObservableAdapter::StartResult::NoSensors) {
                    yError() << LogPrefix << key << "has no sensors";
                }
                else {
                    yError() << LogPrefix << key << "did not provide its sensors within"
                             << m_pImpl->startupTimeout << "s";
                }
                m_pImpl->stopInputs();
                return false;
            }
            observable = adapter.get();
            m_pImpl->adapters.push_back(std::move(adapter));
            yInfo() << LogPrefix << key << "is polled every" << m_pImpl->pollingPeriod << "s";
        }
        else {
            yError() << LogPrefix << key << "implements neither IWearObservable nor IWear";
            m_pImpl->stopInputs();
            return false;
        }
        inputs.push_back(observable);
        m_pImpl->inputNames.push_back(key);
    }

    // Merge the metadata
    std::vector<const WearableMetadata*> metadata;
    for (const auto* input : inputs) {
        metadata.push_back(&input->getWearableMetadata());
    }
    std::vector<sensor::SensorName> clashes;
    {
        std::lock_guard<std::mutex> lock(m_pImpl->mutex);
        clashes = m_pImpl->merger.configure(metadata);
    }
    if (!clashes.empty()) {
        for (const auto& name : clashes) {
            yError() << LogPrefix << "Sensor" << name << "is provided by more than one input";
        }
        m_pImpl->stopInputs();
        return false;
    }
    configureFrameBackedIWear(m_pImpl->wearableName + Separator, m_pImpl->merger.metadata());

    // Observe the inputs
    for (std::size_t k = 0; k < inputs.size(); ++k) {
        auto consumer = std::make_unique<WearableFrameConsumer>(
            [this, k](const WearableFrame& frame) {
                std::lock_guard<std::mutex> lock(m_pImpl->mutex);
                if (!m_pImpl->merger.update(k, frame)) {
                    yWarningThrottle(5.0) << LogPrefix << "Frame of" << m_pImpl->inputNames[k]
                                          << "does not match its metadata, ignored";
                    return;
                }
                WearableFrame& merged = m_pImpl->merger.frame();
                const double now = yarp::os::Time::now();
                merged.timestamp = {now, ++m_pImpl->sequenceNumber};
                updateFrameBackedIWear(merged);
                m_pImpl->lastStamp =
                    yarp::os::Stamp(static_cast<int>(m_pImpl->sequenceNumber % 0x7FFFFFFF), now);
                if (m_pImpl->merger.hasAllInputs()) {
                    m_pImpl->inputsReceived.notify_all();
                    m_pImpl->dispatcher.dispatch(merged);
                }
            },
            hde::event_utils::DeliveryConfig::makeBlocking());
        if (consumer->start(*inputs[k]) != RegistrationResult::Registered) {
            yError() << LogPrefix << "Failed to observe" << m_pImpl->inputNames[k];
            m_pImpl->stopInputs();
            return false;
        }
        m_pImpl->consumers.push_back(std::move(consumer));
    }

    // Poll the IWear inputs
    if (!m_pImpl->adapters.empty()) {
        setPeriod(m_pImpl->pollingPeriod);
        if (!start()) {
            yError() << LogPrefix << "Failed to start the polling thread";
            m_pImpl->stopInputs();
            return false;
        }
    }

    // Wait for every input to publish
    {
        std::unique_lock<std::mutex> lock(m_pImpl->mutex);
        const bool received =
            m_pImpl->inputsReceived.wait_for(lock,
                                             std::chrono::duration<double>(m_pImpl->startupTimeout),
                                             [this] { return m_pImpl->merger.hasAllInputs(); });
        if (!received) {
            for (std::size_t k = 0; k < inputs.size(); ++k) {
                if (!m_pImpl->merger.inputReceived(k)) {
                    yError() << LogPrefix << m_pImpl->inputNames[k] << "did not publish within"
                             << m_pImpl->startupTimeout << "s";
                }
            }
        }
        if (!received) {
            lock.unlock();
            detachAll();
            return false;
        }
    }

    m_pImpl->attached = true;
    return true;
}

bool IWearObserverRemapper::detachAll()
{
    if (isRunning()) {
        stop();
    }
    m_pImpl->stopInputs();
    m_pImpl->attached = false;
    return true;
}

void IWearObserverRemapper::run()
{
    for (auto& adapter : m_pImpl->adapters) {
        adapter->update();
    }
}

yarp::os::Stamp IWearObserverRemapper::getLastInputStamp()
{
    std::lock_guard<std::mutex> lock(m_pImpl->mutex);
    return m_pImpl->lastStamp;
}

const WearableMetadata& IWearObserverRemapper::getWearableMetadata() const
{
    return m_pImpl->merger.metadata();
}

RegistrationResult IWearObserverRemapper::registerWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.registerObserver(observer);
}

RegistrationResult IWearObserverRemapper::unregisterWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.unregisterObserver(observer);
}
