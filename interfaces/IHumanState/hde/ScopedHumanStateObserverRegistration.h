// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_SCOPEDHUMANSTATEOBSERVERREGISTRATION
#define HDE_SCOPEDHUMANSTATEOBSERVERREGISTRATION

#include <hde/interfaces/IHumanStateObservable.h>
#include <hde/interfaces/IHumanStateObserver.h>

namespace hde {
    class ScopedHumanStateObserverRegistration;
} // namespace hde

/**
 * @brief Registration of an observer to an observable, automatically unregistered on reset or
 * destruction.
 *
 * The observable must outlive the registration.
 */
class hde::ScopedHumanStateObserverRegistration
{
public:
    ScopedHumanStateObserverRegistration() = default;

    ~ScopedHumanStateObserverRegistration() { reset(); }

    ScopedHumanStateObserverRegistration(const ScopedHumanStateObserverRegistration&) = delete;
    ScopedHumanStateObserverRegistration&
    operator=(const ScopedHumanStateObserverRegistration&) = delete;

    ScopedHumanStateObserverRegistration(ScopedHumanStateObserverRegistration&& other) noexcept
        : m_observable(other.m_observable)
        , m_observer(other.m_observer)
    {
        other.m_observable = nullptr;
        other.m_observer = nullptr;
    }

    ScopedHumanStateObserverRegistration&
    operator=(ScopedHumanStateObserverRegistration&& other) noexcept
    {
        if (this != &other) {
            reset();
            m_observable = other.m_observable;
            m_observer = other.m_observer;
            other.m_observable = nullptr;
            other.m_observer = nullptr;
        }
        return *this;
    }

    /**
     * @brief Register an observer, unregistering the currently registered one if any.
     * @param observable The observable to register to.
     * @param observer The observer to register.
     * @return True on success, false if the registration failed.
     */
    bool reset(hde::interfaces::IHumanStateObservable& observable,
               hde::interfaces::IHumanStateObserver& observer)
    {
        reset();
        if (!observable.registerHumanStateObserver(observer)) {
            return false;
        }
        m_observable = &observable;
        m_observer = &observer;
        return true;
    }

    /**
     * @brief Unregister the registered observer, if any.
     */
    void reset()
    {
        if (m_observable) {
            m_observable->unregisterHumanStateObserver(*m_observer);
            m_observable = nullptr;
            m_observer = nullptr;
        }
    }

    /**
     * @brief Check whether an observer is registered.
     * @return True if an observer is registered, false otherwise.
     */
    bool isRegistered() const { return m_observable != nullptr; }

private:
    hde::interfaces::IHumanStateObservable* m_observable{nullptr};
    hde::interfaces::IHumanStateObserver* m_observer{nullptr};
};

#endif // HDE_SCOPEDHUMANSTATEOBSERVERREGISTRATION
