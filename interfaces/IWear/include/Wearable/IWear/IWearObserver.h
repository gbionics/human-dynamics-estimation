// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_IWEAR_IWEAROBSERVER_H
#define WEARABLE_IWEAR_IWEAROBSERVER_H

#include "Wearable/IWear/WearableFrame.h"

namespace wearable {
    class IWearObserver;
} // namespace wearable

/**
 * @brief Interface of the objects that receive wearable frames.
 */
class wearable::IWearObserver
{
public:
    virtual ~IWearObserver() = default;

    /**
     * @brief Called by the observable when a new frame is available.
     *
     * The method runs on a thread owned by the observable: it should return quickly and it must not
     * register or unregister observers.
     *
     * @param frame The new frame, in the order of the observable metadata.
     */
    virtual void onWearableFrame(const WearableFrame& frame) = 0;
};

#endif // WEARABLE_IWEAR_IWEAROBSERVER_H
