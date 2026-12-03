// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_WEARABLE_UTILS_IWEAROBSERVABLEADAPTER_H
#define HDE_WEARABLE_UTILS_IWEAROBSERVABLEADAPTER_H

#include <Wearable/IWear/IWear.h>
#include <Wearable/IWear/IWearObservable.h>
#include <hde/event_utils/EventDelivery.h>

#include <chrono>
#include <functional>
#include <memory>

namespace wearable {
    class IWearObservableAdapter;
} // namespace wearable

/**
 * @brief Exposes a polling-only IWear device as an IWearObservable.
 *
 * The owner calls update() periodically: it reads all the sensors and publishes a frame when the
 * device timestamp advances. If the device keeps its sequence number at zero, a frame is published
 * at every update. Sensors are read one by one, so a frame can mix samples of different instants,
 * as when polling the device directly.
 */
class wearable::IWearObservableAdapter final : public wearable::IWearObservable
{
public:
    enum class StartResult
    {
        Started,
        AlreadyStarted,
        /// The device was still waiting for the first read at the timeout.
        Timeout,
        NoSensors
    };

    /**
     * @param iWear The device. It must outlive the adapter.
     * @param clock Returns the current time in seconds, used when the device has no timestamp.
     * @param config The delivery settings of the observers.
     */
    IWearObservableAdapter(const IWear& iWear,
                           std::function<double()> clock,
                           hde::event_utils::DeliveryConfig config = {});
    ~IWearObservableAdapter() override;

    IWearObservableAdapter(const IWearObservableAdapter&) = delete;
    IWearObservableAdapter& operator=(const IWearObservableAdapter&) = delete;

    /**
     * @brief Wait for the device to provide its sensors and build the metadata.
     * @param timeout Maximum time to wait for the device to leave WaitingForFirstRead.
     * @return The result of the start.
     */
    StartResult start(std::chrono::duration<double> timeout);

    /**
     * @brief Read the device and publish a frame if its timestamp advanced. Does nothing before
     * start(), after stop() or without observers.
     */
    void update();

    /**
     * @brief Stop publishing and remove all the observers.
     */
    void stop();

    // IWearObservable
    const WearableMetadata& getWearableMetadata() const override;
    RegistrationResult registerWearObserver(IWearObserver& observer) override;
    RegistrationResult unregisterWearObserver(IWearObserver& observer) override;

private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;
};

#endif // HDE_WEARABLE_UTILS_IWEAROBSERVABLEADAPTER_H
