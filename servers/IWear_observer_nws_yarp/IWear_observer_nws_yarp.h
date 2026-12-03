// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_SERVERS_IWEAR_OBSERVER_NWS_YARP
#define WEARABLE_SERVERS_IWEAR_OBSERVER_NWS_YARP

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IMultipleWrapper.h>
#include <yarp/dev/IWrapper.h>

#include <memory>

namespace wearable::servers {
    class IWear_observer_nws_yarp;
} // namespace wearable::servers

/**
 * @brief Network wrapper server that publishes every frame of the attached IWearObservable.
 *
 * Each frame is published as a trintrin::msgs::WearableData message containing all the sensors,
 * with the frame timestamp and sequence number in the port envelope.
 *
 * Parameters:
 * | Name                    | Type   | Default         | Description                             |
 * |-------------------------|--------|-----------------|-----------------------------------------|
 * | outputPort              | string | -               | Name of the output port                 |
 * | producerName            | string | IWear name      | Producer name written in the messages   |
 * | strictWrite             | bool   | true            | Wait for the previous message to be     |
 * |                         |        |                 | sent before writing                     |
 * | deliveryMode            | string | blocking        | blocking or non_blocking                |
 * | deliveryQueueSize       | int    | 1               | Frames queued in non_blocking mode      |
 * | deliveryStopGracePeriod | double | 0.0             | Time to publish pending frames on detach|
 *
 * In blocking mode, a strict write blocks the thread notifying the frames. Producers that run a
 * computation loop should notify from their own dispatch thread (non_blocking delivery), or this
 * server should use non_blocking delivery.
 */
class wearable::servers::IWear_observer_nws_yarp final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IWrapper
    , public yarp::dev::IMultipleWrapper
{
private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;

public:
    IWear_observer_nws_yarp();
    ~IWear_observer_nws_yarp() override;

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IWrapper
    bool attach(yarp::dev::PolyDriver* poly) override;
    bool detach() override;

    // IMultipleWrapper
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;
};

#endif // WEARABLE_SERVERS_IWEAR_OBSERVER_NWS_YARP
