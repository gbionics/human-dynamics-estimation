// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_WEARABLE_UTILS_LATESTWEARABLEFRAME_H
#define HDE_WEARABLE_UTILS_LATESTWEARABLEFRAME_H

#include <hde/wearable_utils/WearableFrameConsumer.h>

#include <mutex>

namespace wearable {
    class LatestWearableFrame;
} // namespace wearable

/**
 * @brief Keeps the latest frame of an observable, for consumers that run their own periodic loop.
 */
class wearable::LatestWearableFrame
{
public:
    LatestWearableFrame() = default;

    /**
     * @brief Register to an observable.
     * @return The result of the registration.
     */
    RegistrationResult start(IWearObservable& observable) { return m_consumer.start(observable); }

    /**
     * @brief Unregister from the observable.
     */
    void stop() { m_consumer.stop(); }

    /**
     * @brief Copy the latest frame.
     * @param frame Set to the latest frame, if any frame was received.
     * @return True if a frame was received since the previous call.
     */
    bool get(WearableFrame& frame)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_hasFrame) {
            frame = m_frame;
        }
        const bool isNew = m_isNew;
        m_isNew = false;
        return isNew;
    }

private:
    void store(const WearableFrame& frame)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_frame = frame;
        m_hasFrame = true;
        m_isNew = true;
    }

    std::mutex m_mutex;
    WearableFrame m_frame;
    bool m_hasFrame = false;
    bool m_isNew = false;
    // Last member, so that it unregisters before the other members are destroyed
    // Blocking: storing the frame is cheap, and a queue would only delay the latest one
    WearableFrameConsumer m_consumer{[this](const WearableFrame& frame) { store(frame); },
                                     hde::event_utils::DeliveryConfig::makeBlocking()};
};

#endif // HDE_WEARABLE_UTILS_LATESTWEARABLEFRAME_H
