// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_DEVICES_HUMANLOGGERUTILS
#define HDE_DEVICES_HUMANLOGGERUTILS

#include <robometry/BufferManager.h>

#include <yarp/os/LogStream.h>
#include <yarp/os/Searchable.h>

#include <string>
#include <vector>

namespace hde::devices::logger_utils {

    inline const std::string BasePositionChannel = "human_state::base_position";
    inline const std::string BaseOrientationChannel = "human_state::base_orientation";
    inline const std::string BaseVelocityChannel = "human_state::base_velocity";
    inline const std::string JointPositionsChannel = "joints_state::positions";
    inline const std::string JointVelocitiesChannel = "joints_state::velocities";

    /**
     * @brief Load the robometry buffer configuration from the device configuration.
     *
     * Reads experimentName and n_samples (required), path, yarp_robot_name, save_periodically,
     * save_period (required if save_periodically), data_threshold and auto_save.
     *
     * @param config The device configuration.
     * @param bufferConfig The buffer configuration to fill.
     * @param logPrefix The prefix of the log messages.
     * @return True on success, false if a parameter is missing or nothing would be saved.
     */
    inline bool loadBufferConfig(const yarp::os::Searchable& config,
                                 robometry::BufferConfig& bufferConfig,
                                 const std::string& logPrefix)
    {
        if (config.check("experimentName") && config.find("experimentName").isString()) {
            bufferConfig.filename = config.find("experimentName").asString();
        }
        else {
            yError() << logPrefix << " missing parameter: experimentName";
            return false;
        }

        if (config.check("path") && config.find("path").isString()) {
            bufferConfig.path = config.find("path").asString();
        }

        if (config.check("n_samples") && config.find("n_samples").isInt32()) {
            bufferConfig.n_samples = config.find("n_samples").asInt32();
        }
        else {
            yError() << logPrefix << " missing parameter: n_samples";
            return false;
        }

        if (config.check("save_periodically") && config.find("save_periodically").isBool()) {
            bufferConfig.save_periodically = config.find("save_periodically").asBool();
        }

        const std::string defaultYarpRobotName = "human-gazebo";
        if (config.check("yarp_robot_name") && config.find("yarp_robot_name").isString()) {
            bufferConfig.yarp_robot_name = config.find("yarp_robot_name").asString();
        }
        else {
            bufferConfig.yarp_robot_name = defaultYarpRobotName;
            yInfo() << logPrefix << " missing parameter: yarp_robot_name using default value: "
                    << defaultYarpRobotName;
        }

        if (bufferConfig.save_periodically) {
            if (config.check("save_period") && config.find("save_period").isFloat64()) {
                bufferConfig.save_period = config.find("save_period").asFloat64();
            }
            else {
                yError() << logPrefix << " missing parameter: save_period";
                return false;
            }

            if (config.check("data_threshold") && config.find("data_threshold").isInt32()) {
                bufferConfig.data_threshold = config.find("data_threshold").asInt32();
            }
        }

        if (config.check("auto_save") && config.find("auto_save").isBool()) {
            bufferConfig.auto_save = config.find("auto_save").asBool();
        }

        bufferConfig.mat_file_version = matioCpp::FileVersion::MAT7_3;

        if (!(bufferConfig.auto_save || bufferConfig.save_periodically)) {
            yError() << logPrefix
                     << " both auto_save and save_periodically are set to false, nothing will be "
                        "saved.";
            return false;
        }

        return true;
    }

    /**
     * @brief Add the human state channels to a buffer manager.
     * @param bufferManager The buffer manager.
     * @param jointNames The names of the logged joints.
     * @return True on success, false otherwise.
     */
    inline bool addHumanStateChannels(robometry::BufferManager& bufferManager,
                                      const std::vector<std::string>& jointNames)
    {
        const std::size_t numberOfJoints = jointNames.size();
        bool ok = bufferManager.addChannel({BasePositionChannel, {3, 1}});
        ok = ok && bufferManager.addChannel({BaseOrientationChannel, {4, 1}});
        ok = ok && bufferManager.addChannel({BaseVelocityChannel, {6, 1}});
        ok = ok && bufferManager.addChannel({JointPositionsChannel, {numberOfJoints, 1}, jointNames});
        ok = ok
             && bufferManager.addChannel({JointVelocitiesChannel, {numberOfJoints, 1}, jointNames});
        return ok;
    }

    /**
     * @brief Save the buffers if they are not saved automatically, and the buffer configuration
     * as json if requested.
     * @param bufferManager The buffer manager.
     * @param autoSave Whether the buffers are saved automatically by the buffer manager.
     * @param saveConfiguration Whether to save the buffer configuration.
     * @return True on success, false if the configuration could not be saved.
     */
    inline bool saveBuffers(robometry::BufferManager& bufferManager,
                            bool autoSave,
                            bool saveConfiguration)
    {
        if (!autoSave) {
            bufferManager.saveToFile();
        }
        if (saveConfiguration) {
            const robometry::BufferConfig config = bufferManager.getBufferConfig();
            return bufferConfigToJson(config,
                                      config.path + "bufferConfig" + config.filename + ".json");
        }
        return true;
    }

} // namespace hde::devices::logger_utils

#endif // HDE_DEVICES_HUMANLOGGERUTILS
