// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_DEVICES_HUMANLOGGEROBSERVER
#define HDE_DEVICES_HUMANLOGGEROBSERVER

#include <hde/interfaces/IHumanStateObserver.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IMultipleWrapper.h>

#include <memory>

namespace hde::devices {
    class HumanLoggerObserver;
} // namespace hde::devices

/**
 * @brief Device that logs to a MATLAB file every human state snapshot produced by the attached
 * hde::interfaces::IHumanStateObservable.
 *
 * Each sample is logged with the timestamp of its snapshot. The channels are created when the
 * first snapshot is received, using its joint names. Missing measurements are logged as NaN.
 *
 * Parameters:
 * | Name                           | Type   | Default      | Description                       |
 * |--------------------------------|--------|--------------|-----------------------------------|
 * | experimentName                 | string | -            | Name of the saved file            |
 * | n_samples                      | int    | -            | Size of the buffers               |
 * | path                           | string | current dir  | Directory of the saved file       |
 * | yarp_robot_name                | string | human-gazebo | Robot name stored in the file     |
 * | save_periodically              | bool   | false        | Save the buffers periodically     |
 * | save_period                    | double | -            | Required if save_periodically     |
 * | data_threshold                 | int    | 0            | Minimum samples to save a file    |
 * | auto_save                      | bool   | false        | Save the buffers on close         |
 * | saveBufferManagerConfiguration | bool   | false        | Save the configuration as json    |
 *
 * At least one of save_periodically and auto_save must be true.
 */
class hde::devices::HumanLoggerObserver final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IMultipleWrapper
    , public hde::interfaces::IHumanStateObserver
{
private:
    class impl;
    std::unique_ptr<impl> pImpl;

public:
    HumanLoggerObserver();
    ~HumanLoggerObserver() override;

    // DeviceDriver interface
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IMultipleWrapper interface
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;

    // IHumanStateObserver interface
    void onHumanState(const hde::HumanState& state) override;
};

#endif // HDE_DEVICES_HUMANLOGGEROBSERVER
