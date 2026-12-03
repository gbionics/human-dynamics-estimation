// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_DEVICES_IWEAROBSERVERREMAPPER
#define WEARABLE_DEVICES_IWEAROBSERVERREMAPPER

#include <Wearable/IWear/FrameBackedIWear.h>
#include <Wearable/IWear/IWearObservable.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IMultipleWrapper.h>
#include <yarp/dev/IPreciselyTimed.h>
#include <yarp/os/PeriodicThread.h>

#include <memory>

namespace wearable::devices {
    class IWearObserverRemapper;
} // namespace wearable::devices

/**
 * @brief Merges the frames of several attached devices into a single frame.
 *
 * Attached devices implementing IWearObservable are observed directly; devices implementing only
 * IWear are polled by a single thread, every pollingPeriod. A merged frame is published each time
 * an input publishes a frame, once every input published at least one. The merged data is exposed
 * through IWearObservable and IWear.
 *
 * attachAll() fails if a sensor name is provided by more than one input, or if an input does not
 * publish within startupTimeout.
 *
 * Parameters:
 * | Name                    | Type   | Default               | Description                       |
 * |-------------------------|--------|-----------------------|-----------------------------------|
 * | wearableName            | string | IWearObserverRemapper | Name returned by getWearableName  |
 * | startupTimeout          | double | 10.0                  | Time to wait for the inputs, in s |
 * | pollingPeriod           | double | 0.01                  | Period of polling IWear inputs    |
 * | deliveryMode            | string | blocking              | blocking or non_blocking          |
 * | deliveryQueueSize       | int    | 1                     | Frames queued per observer        |
 * | deliveryStopGracePeriod | double | 0.0                   | Time to deliver pending frames    |
 */
class wearable::devices::IWearObserverRemapper final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IMultipleWrapper
    , public yarp::dev::IPreciselyTimed
    , public wearable::FrameBackedIWear
    , public wearable::IWearObservable
    , private yarp::os::PeriodicThread
{
private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;

public:
    IWearObserverRemapper();
    ~IWearObserverRemapper() override;

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IMultipleWrapper
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;

    // PeriodicThread, polling the IWear inputs
    void run() override;

    // IPreciselyTimed
    yarp::os::Stamp getLastInputStamp() override;

    // IWearObservable
    const WearableMetadata& getWearableMetadata() const override;
    RegistrationResult registerWearObserver(IWearObserver& observer) override;
    RegistrationResult unregisterWearObserver(IWearObserver& observer) override;
};

#endif // WEARABLE_DEVICES_IWEAROBSERVERREMAPPER
