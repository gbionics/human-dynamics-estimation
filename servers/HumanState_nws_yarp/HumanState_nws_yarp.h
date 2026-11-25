// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_DEVICES_HUMANSTATE_NWS_YARP
#define HDE_DEVICES_HUMANSTATE_NWS_YARP

#include <hde/interfaces/IHumanStateObserver.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IMultipleWrapper.h>
#include <yarp/dev/IWrapper.h>
#include <yarp/os/PeriodicThread.h>

#include <memory>

namespace hde {
    namespace servers {
        class HumanState_nws_yarp;
    } // namespace servers
} // namespace hde

/**
 * @brief Network wrapper server that publishes the human state of the attached device.
 *
 * If the attached device implements hde::interfaces::IHumanStateObservable, every snapshot is
 * published as soon as it is produced. Otherwise, hde::interfaces::IHumanState is polled
 * periodically. The timestamp and sequence number of each snapshot are sent in the port envelope.
 */
class hde::servers::HumanState_nws_yarp final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IWrapper
    , public yarp::dev::IMultipleWrapper
    , public yarp::os::PeriodicThread
    , public hde::interfaces::IHumanStateObserver
{
private:
    class impl;
    std::unique_ptr<impl> pImpl;

public:
    HumanState_nws_yarp();
    ~HumanState_nws_yarp() override;

    // DeviceDriver interface
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // PeriodicThread
    void run() override;
    void threadRelease() override;

    // IWrapper interface
    bool attach(yarp::dev::PolyDriver* poly) override;
    bool detach() override;

    // IMultipleWrapper interface
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;

    // IHumanStateObserver interface
    void onHumanState(const hde::HumanState& state) override;
};

#endif // HDE_DEVICES_HUMANSTATE_NWS_YARP
