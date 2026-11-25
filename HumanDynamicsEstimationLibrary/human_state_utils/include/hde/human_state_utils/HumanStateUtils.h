// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_HUMAN_STATE_UTILS_HUMANSTATEUTILS_H
#define HDE_HUMAN_STATE_UTILS_HUMANSTATEUTILS_H

#include <hde/HumanState.h>
#include <hde/HumanStateObserverList.h>
#include <hde/interfaces/IHumanState.h>
#include <hde/interfaces/IHumanStateObservable.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/Searchable.h>
#include <yarp/os/Stamp.h>

#include <cstddef>
#include <string>

namespace trintrin::msgs {
    class HumanState;
} // namespace trintrin::msgs

namespace hde::utils::human_state {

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
     * Missing fields are written as NaN, keeping the size expected by older clients.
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
     * Empty lists and values containing NaN are converted to missing fields.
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
     * @param includeNames Whether to read the joint and base names.
     * @return The snapshot.
     */
    hde::HumanState readHumanState(const hde::interfaces::IHumanState& iHumanState,
                                   double timestamp,
                                   bool includeNames);

    /**
     * @brief View the human state interfaces implemented by a device.
     * @param poly The device.
     * @param observable Set to the IHumanStateObservable interface, or nullptr if not available.
     * @param iHumanState Set to the IHumanState interface, or nullptr if not available.
     * @return True if at least one of the interfaces is available.
     */
    bool viewHumanStateSource(yarp::dev::PolyDriver* poly,
                              hde::interfaces::IHumanStateObservable*& observable,
                              hde::interfaces::IHumanState*& iHumanState);

} // namespace hde::utils::human_state

#endif // HDE_HUMAN_STATE_UTILS_HUMANSTATEUTILS_H
