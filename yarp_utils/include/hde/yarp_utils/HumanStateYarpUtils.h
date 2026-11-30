// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_YARP_UTILS_HUMANSTATEYARPUTILS_H
#define HDE_YARP_UTILS_HUMANSTATEYARPUTILS_H

#include <hde/HumanState.h>
#include <hde/HumanStateObserverList.h>
#include <hde/interfaces/IHumanState.h>

#include <yarp/os/Searchable.h>
#include <yarp/os/Stamp.h>

#include <cstddef>
#include <string>

namespace trintrin::msgs {
    class HumanState;
} // namespace trintrin::msgs

namespace hde::yarp_utils {

    /**
     * @brief Dispatch settings of a hde::HumanStateObserverList.
     */
    struct ObserverDispatchConfig
    {
        hde::HumanStateObserverList::Dispatch dispatch = hde::HumanStateObserverList::Dispatch::Sync;
        std::size_t queueSize = 1;
    };

    /**
     * @brief Parse the observerDispatch ("sync" or "async") and observerQueueSize (>= 1) options.
     * @param config The device configuration.
     * @param dispatchConfig Contains the defaults on input, the parsed settings on output.
     * @param logPrefix The prefix of the log messages.
     * @return True on success, false if an option is not valid.
     */
    bool parseObserverDispatchConfig(const yarp::os::Searchable& config,
                                     ObserverDispatchConfig& dispatchConfig,
                                     const std::string& logPrefix);

    /**
     * @brief Convert a snapshot to a network message and its envelope.
     *
     * Missing joint and base velocities are written as empty lists. Missing CoM position and
     * velocity are written as NaN, since their fields have a fixed size.
     *
     * @param state The snapshot.
     * @param message The message to fill.
     * @param stamp The envelope to fill with the snapshot timestamp and sequence number.
     */
    void toMessage(const hde::HumanState& state,
                   trintrin::msgs::HumanState& message,
                   yarp::os::Stamp& stamp);

    /**
     * @brief Convert a network message and its envelope to a snapshot.
     *
     * Empty joint velocities, base velocity without 6 values, and CoM fields containing NaN are
     * converted to missing fields.
     *
     * @param message The message.
     * @param stamp The envelope of the message.
     * @param state The snapshot to fill. Its timestamp and sequence number are left unchanged if
     * the envelope is not valid.
     * @return True if the timestamp and sequence number were read from the envelope.
     */
    bool fromMessage(const trintrin::msgs::HumanState& message,
                     const yarp::os::Stamp& stamp,
                     hde::HumanState& state);

    /**
     * @brief Build a snapshot by reading an IHumanState interface.
     * @param iHumanState The interface to read.
     * @param timestamp The timestamp assigned to the snapshot.
     * @return The snapshot.
     */
    hde::HumanState readHumanState(const hde::interfaces::IHumanState& iHumanState,
                                   double timestamp);

} // namespace hde::yarp_utils

#endif // HDE_YARP_UTILS_HUMANSTATEYARPUTILS_H
