// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_INTERFACES_IHUMANSTATEOBSERVER
#define HDE_INTERFACES_IHUMANSTATEOBSERVER

#include <hde/HumanState.h>

namespace hde {
    namespace interfaces {
        class IHumanStateObserver;
    } // namespace interfaces
} // namespace hde

/**
 * @brief Interface of the objects that receive hde::HumanState events.
 */
class hde::interfaces::IHumanStateObserver
{
public:
    virtual ~IHumanStateObserver() = default;

    /**
     * @brief Called by the observable as soon as a new snapshot is available.
     *
     * The method runs on a thread owned by the observable, either its producer thread or a
     * dispatch thread: it should return quickly and it must not register or unregister observers.
     *
     * @param state The new human state snapshot.
     */
    virtual void onHumanState(const hde::HumanState& state) = 0;
};

#endif // HDE_INTERFACES_IHUMANSTATEOBSERVER
