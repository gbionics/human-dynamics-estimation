// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_IFRAMETRANSFORMTOIWEAROBSERVABLE
#define WEARABLE_IFRAMETRANSFORMTOIWEAROBSERVABLE

#include "IFrameTransformToIWear.h"

#include <Wearable/IWear/IWearObservable.h>

#include <yarp/os/PeriodicThread.h>

#include <memory>

namespace wearable::devices {
    class IFrameTransformToIWearObservable;
} // namespace wearable::devices

/**
 * @brief IFrameTransformToIWear that also publishes its pose sensors through IWearObservable.
 *
 * After attach, a periodic thread reads all the transforms and publishes a frame, while observers
 * are registered. The metadata is available after attach.
 *
 * Parameters, in addition to the ones of IFrameTransformToIWear:
 * | Name                    | Type   | Default      | Description |
 * |-------------------------|--------|--------------|----------------------------------------------|
 * | period                  | double | 0.01         | Period of the frame publication, in seconds |
 * | deliveryMode            | string | non_blocking | blocking or non_blocking | |
 * deliveryQueueSize       | int    | 1            | Frames queued per observer in non_blocking   |
 * | deliveryStopGracePeriod | double | 0.0          | Time to deliver pending frames on close |
 */
class wearable::devices::IFrameTransformToIWearObservable final
    : public wearable::devices::IFrameTransformToIWear
    , public wearable::IWearObservable
    , private yarp::os::PeriodicThread
{
private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;

public:
    IFrameTransformToIWearObservable();
    ~IFrameTransformToIWearObservable() override;

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IWrapper
    bool attach(yarp::dev::PolyDriver* poly) override;
    bool detach() override;

    // PeriodicThread
    void run() override;

    // IWearObservable
    const WearableMetadata& getWearableMetadata() const override;
    RegistrationResult registerWearObserver(IWearObserver& observer) override;
    RegistrationResult unregisterWearObserver(IWearObserver& observer) override;
};

#endif // WEARABLE_IFRAMETRANSFORMTOIWEAROBSERVABLE
