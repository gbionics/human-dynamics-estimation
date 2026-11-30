// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_SERVERS_HUMANSTATE_OBSERVER_NWS_YARP
#define HDE_SERVERS_HUMANSTATE_OBSERVER_NWS_YARP

#include <hde/interfaces/IHumanStateObserver.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IMultipleWrapper.h>
#include <yarp/dev/IWrapper.h>

#include <memory>

namespace hde::servers {
    class HumanState_observer_nws_yarp;
} // namespace hde::servers

/**
 * @brief Network wrapper server that publishes every human state snapshot produced by the attached
 * hde::interfaces::IHumanStateObservable, as soon as it is produced.
 *
 * The timestamp and sequence number of each snapshot are sent in the port envelope. Missing
 * joint and base velocities are sent as empty lists, missing CoM position and velocity as NaN.
 *
 * Parameters:
 * | Name        | Type   | Default | Description                                            |
 * |-------------|--------|---------|--------------------------------------------------------|
 * | outputPort  | string | -       | Name of the output port                                |
 * | strictWrite | bool   | true    | Wait for the previous message to be sent before writing |
 *
 * A strict write blocks the thread notifying the observers. The producers that run a computation
 * loop, such as HumanStateProvider, notify from a dedicated dispatch thread by default, so that
 * their loop is not blocked.
 */
class hde::servers::HumanState_observer_nws_yarp final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IWrapper
    , public yarp::dev::IMultipleWrapper
    , public hde::interfaces::IHumanStateObserver
{
private:
    class impl;
    std::unique_ptr<impl> pImpl;

public:
    HumanState_observer_nws_yarp();
    ~HumanState_observer_nws_yarp() override;

    // DeviceDriver interface
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IWrapper interface
    bool attach(yarp::dev::PolyDriver* poly) override;
    bool detach() override;

    // IMultipleWrapper interface
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;

    // IHumanStateObserver interface
    void onHumanState(const hde::HumanState& state) override;
};

#endif // HDE_SERVERS_HUMANSTATE_OBSERVER_NWS_YARP
