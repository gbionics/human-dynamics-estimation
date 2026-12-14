// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_IWEAR_IWEAROBSERVABLE_H
#define WEARABLE_IWEAR_IWEAROBSERVABLE_H

#include "Wearable/IWear/IWearObserver.h"
#include "Wearable/IWear/WearableFrame.h"

namespace wearable {
    class IWearObservable;

    /**
     * @brief Result of registering or unregistering an observer.
     */
    enum class RegistrationResult
    {
        Registered,
        Unregistered,
        AlreadyRegistered,
        NotRegistered,
        /// The observable is closed and does not accept observers anymore.
        Stopped
    };
} // namespace wearable

/**
 * @brief Interface of the objects that publish wearable frames to registered observers.
 *
 * Observers must unregister before the observable is closed, and must not register or unregister
 * from within a notification.
 */
class wearable::IWearObservable
{
public:
    virtual ~IWearObservable() = default;

    /**
     * @brief Get the sensors of the published frames.
     *
     * Available once the device is ready (after open, or after attach for devices that get their
     * sensors from other devices), and constant until it is closed.
     */
    virtual const WearableMetadata& getWearableMetadata() const = 0;

    /**
     * @brief Register an observer that will be notified of every new frame.
     * @param observer The observer. It must stay valid until it is unregistered.
     * @return Registered, AlreadyRegistered or Stopped.
     */
    virtual RegistrationResult registerWearObserver(IWearObserver& observer) = 0;

    /**
     * @brief Unregister an observer. When the method returns, the observer is not notified anymore.
     * @param observer The observer.
     * @return Unregistered or NotRegistered.
     */
    virtual RegistrationResult unregisterWearObserver(IWearObserver& observer) = 0;
};

#endif // WEARABLE_IWEAR_IWEAROBSERVABLE_H
