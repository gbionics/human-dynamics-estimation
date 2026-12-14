// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_DEVICES_FAKEIWEAR
#define WEARABLE_DEVICES_FAKEIWEAR

#include <Wearable/IWear/FrameBackedIWear.h>
#include <Wearable/IWear/IWearObservable.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IPreciselyTimed.h>
#include <yarp/os/PeriodicThread.h>

#include <memory>

namespace wearable::devices {
    class FakeIWear;
} // namespace wearable::devices

/**
 * @brief Device producing synthetic wearable data, to test the wearable pipeline without sensors.
 *
 * Each sensor is updated at its own rate with deterministic signals (sines with a different phase
 * per sensor). Sensor names are <wearableName>::<type prefix>::<name>, as for the other IWear
 * devices. The data is exposed through IWearObservable and IWear.
 *
 * Parameters:
 * | Name                    | Type   | Default      | Description |
 * |-------------------------|--------|--------------|----------------------------------------------|
 * | wearableName            | string | FakeIWear    | Wearable name, prefix of the sensor names |
 * | period                  | double | 0.01         | Period of the scheduler, in seconds | |
 * sensors                 | list   | -            | List of (name type rate), with type a        |
 * |                         |        |              | SensorType name and rate in Hz | | frequency
 * | double | 0.5          | Frequency of the signals, in Hz              | | skinSize | int    | 4
 * | Number of values of the skin sensors         | | dropSampleEvery         | int    | 0 | Skip
 * one update every N per sensor (0 never),| |                         |        |              |
 * keeping the sequence number, to make gaps    | | errorStatusEvery        | int    | 0 | Set Error
 * status every N updates (0 never)   | | deliveryMode            | string | non_blocking | blocking
 * or non_blocking                     | | deliveryQueueSize       | int    | 1            | Frames
 * queued per observer in non_blocking   | | deliveryStopGracePeriod | double | 0.0          | Time
 * to deliver pending frames on close      |
 *
 * Example: (sensors ((Pelvis VirtualLinkKinSensor 100) (Head OrientationSensor 50)))
 */
class wearable::devices::FakeIWear final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IPreciselyTimed
    , private yarp::os::PeriodicThread
    , public wearable::FrameBackedIWear
    , public wearable::IWearObservable
{
private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;

public:
    FakeIWear();
    ~FakeIWear() override;

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // PeriodicThread
    void run() override;

    // IPreciselyTimed
    yarp::os::Stamp getLastInputStamp() override;

    // IWearObservable
    const WearableMetadata& getWearableMetadata() const override;
    RegistrationResult registerWearObserver(IWearObserver& observer) override;
    RegistrationResult unregisterWearObserver(IWearObserver& observer) override;
};

#endif // WEARABLE_DEVICES_FAKEIWEAR
