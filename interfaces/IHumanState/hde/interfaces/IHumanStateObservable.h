// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_INTERFACES_IHUMANSTATEOBSERVABLE
#define HDE_INTERFACES_IHUMANSTATEOBSERVABLE

#include <hde/interfaces/IHumanStateObserver.h>

namespace hde {
    namespace interfaces {
        class IHumanStateObservable;
    } // namespace interfaces
} // namespace hde

/**
 * @brief Interface of the objects that publish hde::HumanState events to registered observers.
 *
 * Observers must unregister before the observable is closed, and must not register or unregister
 * from within a notification.
 */
class hde::interfaces::IHumanStateObservable
{
public:
    virtual ~IHumanStateObservable() = default;

    /**
     * @brief Register an observer that will be notified of every new snapshot.
     * @param observer The observer. It must stay valid until it is unregistered.
     * @return True on success, false if the observer is already registered.
     */
    virtual bool registerHumanStateObserver(IHumanStateObserver& observer) = 0;

    /**
     * @brief Unregister a previously registered observer.
     *
     * When the method returns, the observer is guaranteed not to be notified anymore.
     *
     * @param observer The observer.
     * @return True on success, false if the observer was not registered.
     */
    virtual bool unregisterHumanStateObserver(IHumanStateObserver& observer) = 0;
};

#endif // HDE_INTERFACES_IHUMANSTATEOBSERVABLE
