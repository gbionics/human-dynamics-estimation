// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_DEVICES_HUMANSTATE_NWC_YARP
#define HDE_DEVICES_HUMANSTATE_NWC_YARP

#include <hde/interfaces/IHumanState.h>
#include <hde/interfaces/IHumanStateObservable.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/os/PeriodicThread.h>
#include <yarp/os/TypedReaderCallback.h>

#include <memory>

namespace trintrin::msgs {
    class HumanState;
}
namespace hde::devices {
    class HumanState_nwc_yarp;
} // namespace hde::devices

/**
 * @brief Network wrapper client that receives the human state published by HumanState_nws_yarp.
 *
 * Every received snapshot is forwarded to the registered hde::interfaces::IHumanStateObserver
 * and stored to be returned by the hde::interfaces::IHumanState getters.
 */
class hde::devices::HumanState_nwc_yarp final
    : public yarp::dev::DeviceDriver
    , public hde::interfaces::IHumanState
    , public hde::interfaces::IHumanStateObservable
    , public yarp::os::TypedReaderCallback<trintrin::msgs::HumanState>
    , public yarp::os::PeriodicThread
{
private:
    class impl;
    std::unique_ptr<impl> pImpl;

public:
    HumanState_nwc_yarp();
    ~HumanState_nwc_yarp() override;

    std::mutex mtx;

    // DeviceDriver interface
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // PeriodicThread
    void run() override;
    void threadRelease() override;

    // TypedReaderCallback
    void onRead(trintrin::msgs::HumanState& humanState) override;

    // IHumanState interface
    std::vector<std::string> getJointNames() const override;
    std::string getBaseName() const override;
    size_t getNumberOfJoints() const override;

    std::vector<double> getJointPositions() const override;
    std::vector<double> getJointVelocities() const override;

    std::array<double, 3> getBasePosition() const override;
    std::array<double, 4> getBaseOrientation() const override;

    std::array<double, 6> getBaseVelocity() const override;

    std::array<double, 3> getCoMPosition() const override;
    std::array<double, 3> getCoMVelocity() const override;

    // IHumanStateObservable interface
    bool registerHumanStateObserver(hde::interfaces::IHumanStateObserver& observer) override;
    bool unregisterHumanStateObserver(hde::interfaces::IHumanStateObserver& observer) override;
};

#endif // HDE_DEVICES_HUMANSTATE_NWC_YARP
