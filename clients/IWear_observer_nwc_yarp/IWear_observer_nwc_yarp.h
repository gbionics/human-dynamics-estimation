// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_CLIENTS_IWEAR_OBSERVER_NWC_YARP
#define WEARABLE_CLIENTS_IWEAR_OBSERVER_NWC_YARP

#include <Wearable/IWear/IWearObservable.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/os/PeriodicThread.h>

#include <memory>

namespace wearable::clients {
    class IWear_observer_nwc_yarp;
} // namespace wearable::clients

/**
 * @brief Network wrapper client that receives the frames published by IWear_observer_nws_yarp.
 *
 * The sensors are learnt from the first received message: open() fails if no message is received
 * within startupTimeout. Later messages with different sensors are ignored. Every received frame is
 * forwarded to the registered observers.
 *
 * Parameters:
 * | Name                    | Type   | Default  | Description                                    |
 * |-------------------------|--------|----------|------------------------------------------------|
 * | dataPort                | string | -        | Name of the server output port                 |
 * | localPort               | string | ...      | Name of the local input port (... is automatic)|
 * | startupTimeout          | double | 10.0     | Time to wait for the first message, in s       |
 * | autoReconnect           | bool   | true     | Reconnect to dataPort when disconnected        |
 * | deliveryMode            | string | blocking | blocking or non_blocking                       |
 * | deliveryQueueSize       | int    | 1        | Frames queued per observer in non_blocking     |
 * | deliveryStopGracePeriod | double | 0.0      | Time to deliver pending frames on close        |
 */
class wearable::clients::IWear_observer_nwc_yarp final
    : public yarp::dev::DeviceDriver
    , private yarp::os::PeriodicThread
    , public wearable::IWearObservable
{
private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;

public:
    IWear_observer_nwc_yarp();
    ~IWear_observer_nwc_yarp() override;

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // PeriodicThread, used to reconnect
    void run() override;

    // IWearObservable
    const WearableMetadata& getWearableMetadata() const override;
    RegistrationResult registerWearObserver(IWearObserver& observer) override;
    RegistrationResult unregisterWearObserver(IWearObserver& observer) override;
};

#endif // WEARABLE_CLIENTS_IWEAR_OBSERVER_NWC_YARP
