// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_WRAPPERS_IWEARLOGGEROBSERVER
#define WEARABLE_WRAPPERS_IWEARLOGGEROBSERVER

#include <yarp/dev/DeviceDriver.h>
#include <yarp/dev/IMultipleWrapper.h>

#include <memory>

namespace wearable::wrappers {
    class IWearLoggerObserver;
} // namespace wearable::wrappers

/**
 * @brief Device that logs to a MATLAB file the frames of the attached IWearObservable.
 *
 * Each sensor sample is logged once, when its sequence number changes, with its own timestamp.
 * Channels have the same names and layout of IWearLogger: the sensor status followed by the sensor
 * values. Each sensor has also a <channel>_sequence_number channel with the sequence number of its
 * samples. Channels are created on the first frame, which also gives the size of the skin sensors.
 * All the sensors are logged.
 *
 * Parameters:
 * | Name                           | Type   | Default      | Description                       |
 * |--------------------------------|--------|--------------|-----------------------------------|
 * | experimentName                 | string | -            | Name of the saved file            |
 * | n_samples                      | int    | -            | Size of the buffers               |
 * | path                           | string | current dir  | Directory of the saved file       |
 * | yarp_robot_name                | string | -            | Robot name stored in the file     |
 * | save_periodically              | bool   | false        | Save the buffers periodically     |
 * | save_period                    | double | -            | Required if save_periodically     |
 * | data_threshold                 | int    | 0            | Minimum samples to save a file    |
 * | auto_save                      | bool   | false        | Save the buffers on close         |
 * | saveBufferManagerConfiguration | bool   | false        | Save the configuration as json    |
 * | deliveryMode                   | string | non_blocking | blocking or non_blocking          |
 * | deliveryQueueSize              | int    | 100          | Frames queued in non_blocking     |
 * | deliveryStopGracePeriod        | double | 2.0          | Time to log pending frames on     |
 * |                                |        |              | detach, in seconds                |
 *
 * At least one of save_periodically and auto_save must be true.
 */
class wearable::wrappers::IWearLoggerObserver final
    : public yarp::dev::DeviceDriver
    , public yarp::dev::IMultipleWrapper
{
private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;

public:
    IWearLoggerObserver();
    ~IWearLoggerObserver() override;

    // DeviceDriver
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // IMultipleWrapper
    bool attachAll(const yarp::dev::PolyDriverList& driverList) override;
    bool detachAll() override;
};

#endif // WEARABLE_WRAPPERS_IWEARLOGGEROBSERVER
