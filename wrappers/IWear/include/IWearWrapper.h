// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef IWEARWRAPPER_H
#define IWEARWRAPPER_H

#include <memory>
#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IWrapper.h>
#include <yarp/dev/IMultipleWrapper.h>
#include <yarp/os/PeriodicThread.h>

namespace wearable {
    namespace wrappers {
        class IWearWrapper;
    }
} // namespace wearable

/**
 * @brief Network wrapper server that publishes the data of the attached wearable device as
 * trintrin::msgs::WearableData messages.
 *
 * Parameters:
 * | Name                    | Type   | Default  | Description                                       |
 * |-------------------------|--------|----------|---------------------------------------------------|
 * | dataPortName            | string | -        | Name of the output port                           |
 * | period                  | double | 0.01     | Publishing period in polling mode, in seconds     |
 * | inputMode               | string | auto     | auto, observer or polling (see below)             |
 * | producerName            | string | ""       | Producer name in observer mode, if the device     |
 * |                         |        |          | does not implement IWear                          |
 * | deliveryMode            | string | blocking | Observer mode: blocking or non_blocking           |
 * | deliveryQueueSize       | int    | 1        | Observer mode: frames queued in non_blocking      |
 * | deliveryStopGracePeriod | double | 0.0      | Observer mode: time to publish pending frames     |
 *
 * Input modes:
 * - polling: IWear and IPreciselyTimed are read every period, as in the previous versions.
 * - observer: every frame of IWearObservable is published as soon as it is produced, with its
 *   timestamp and sequence number in the envelope; period is not used.
 * - auto: observer if the device implements IWearObservable, polling otherwise.
 */
class wearable::wrappers::IWearWrapper
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IWrapper
    , public yarp::dev::IMultipleWrapper
    , public yarp::os::PeriodicThread
{
private:
    class impl;
    std::unique_ptr<impl> pImpl;

public:
    IWearWrapper();
    ~IWearWrapper() override;

    // PeriodicThread
    void run() override;
    void threadRelease() override;

    // DeviceDriver interface
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IWrapper interface
    bool attach(yarp::dev::PolyDriver* poly) override;
    bool detach() override;

    // IMultipleWrapper interface
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;
};

#endif // IWEARWRAPPER_H
