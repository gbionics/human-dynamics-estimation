// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_WEARABLE_UTILS_WEARABLEFRAMECONSUMER_H
#define HDE_WEARABLE_UTILS_WEARABLEFRAMECONSUMER_H

#include <Wearable/IWear/IWearObservable.h>
#include <Wearable/IWear/IWearObserver.h>
#include <hde/event_utils/EventDelivery.h>

#include <functional>
#include <utility>

namespace wearable {
    class WearableFrameConsumer;
    class WearableFrameDispatcher;

    /**
     * @brief Convert the result of an EventDispatcher to the result of IWearObservable.
     */
    inline RegistrationResult toRegistrationResult(hde::event_utils::RegistrationResult result)
    {
        using R = hde::event_utils::RegistrationResult;
        switch (result) {
            case R::Registered:
                return RegistrationResult::Registered;
            case R::Unregistered:
                return RegistrationResult::Unregistered;
            case R::AlreadyRegistered:
                return RegistrationResult::AlreadyRegistered;
            case R::NotRegistered:
                return RegistrationResult::NotRegistered;
            default:
                return RegistrationResult::Stopped;
        }
    }
} // namespace wearable

/**
 * @brief EventDispatcher of wearable frames, to implement IWearObservable.
 */
class wearable::WearableFrameDispatcher
    : public hde::event_utils::
          EventDispatcher<IWearObserver, WearableFrame, &IWearObserver::onWearableFrame>
{
public:
    using EventDispatcher::EventDispatcher;

    RegistrationResult registerObserver(IWearObserver& observer)
    {
        return toRegistrationResult(add(observer));
    }

    RegistrationResult unregisterObserver(IWearObserver& observer)
    {
        return toRegistrationResult(remove(observer));
    }
};

/**
 * @brief Observer that forwards the frames of an observable to a callback, inline or from its own
 * thread.
 *
 * stop() unregisters from the observable and then stops delivering; it is also called on
 * destruction. The observable must outlive the registration.
 */
class wearable::WearableFrameConsumer final : public wearable::IWearObserver
{
public:
    explicit WearableFrameConsumer(std::function<void(const WearableFrame&)> callback,
                                   hde::event_utils::DeliveryConfig config = {})
        : m_consumer(std::move(callback), config)
    {}

    /**
     * @brief Register to an observable.
     * @return The result of the registration; AlreadyRegistered if already started, Stopped if
     * stopped.
     */
    RegistrationResult start(IWearObservable& observable)
    {
        if (m_consumer.isStopped()) {
            return RegistrationResult::Stopped;
        }
        RegistrationResult result = RegistrationResult::AlreadyRegistered;
        m_consumer.start(
            [&] {
                result = observable.registerWearObserver(*this);
                return result == RegistrationResult::Registered;
            },
            [&observable, this] { observable.unregisterWearObserver(*this); });
        return result;
    }

    /**
     * @brief Unregister and stop delivering frames.
     */
    void stop() { m_consumer.stop(); }

    void onWearableFrame(const WearableFrame& frame) override { m_consumer.consume(frame); }

private:
    hde::event_utils::EventConsumer<WearableFrame> m_consumer;
};

#endif // HDE_WEARABLE_UTILS_WEARABLEFRAMECONSUMER_H
