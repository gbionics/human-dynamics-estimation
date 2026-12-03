// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "IWearLoggerObserver.h"

#include <Wearable/IWear/IWearObservable.h>
#include <hde/wearable_utils/WearableFrameConsumer.h>
#include <hde/wearable_utils/WearableLogging.h>
#include <hde/yarp_utils/WearableYarpUtils.h>

#include <robometry/BufferManager.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/LogStream.h>

#include <string>
#include <vector>

namespace {
    constexpr char DeviceName[] = "IWearLoggerObserver";
    constexpr char LogPrefix[] = "IWearLoggerObserver :";
} // namespace

using namespace wearable;
using namespace wearable::wrappers;

namespace {
    constexpr char SequenceNumberSuffix[] = "_sequence_number";

    // Channel names and last logged sequence number of a sensor
    template <typename T>
    struct Channel
    {
        std::string name;
        std::string sequenceNumberName;
        std::size_t lastSequenceNumber = 0;
    };
} // namespace

class IWearLoggerObserver::Impl
{
public:
    robometry::BufferConfig bufferConfig;
    robometry::BufferManager bufferManager;
    bool saveBufferManagerConfiguration = false;
    hde::event_utils::DeliveryConfig deliveryConfig;

    const WearableMetadata* metadata = nullptr;
    std::unique_ptr<WearableFrameConsumer> consumer;

    // Accessed only by the delivering thread, or after unregistering
    SensorLists<Channel> channels;
    bool configured = false;
    bool configurationFailed = false;

    bool loadSettings(const yarp::os::Searchable& config);
    bool configure(const WearableFrame& frame);
    void log(const WearableFrame& frame);
    bool save();
};

bool IWearLoggerObserver::Impl::loadSettings(const yarp::os::Searchable& config)
{
    if (!(config.check("experimentName") && config.find("experimentName").isString())) {
        yError() << LogPrefix << "experimentName option not found or not valid";
        return false;
    }
    bufferConfig.filename = config.find("experimentName").asString();

    if (!(config.check("n_samples") && config.find("n_samples").isInt32())) {
        yError() << LogPrefix << "n_samples option not found or not valid";
        return false;
    }
    bufferConfig.n_samples = config.find("n_samples").asInt32();

    if (config.check("path") && config.find("path").isString()) {
        bufferConfig.path = config.find("path").asString();
    }
    if (config.check("yarp_robot_name") && config.find("yarp_robot_name").isString()) {
        bufferConfig.yarp_robot_name = config.find("yarp_robot_name").asString();
    }

    bufferConfig.save_periodically =
        config.check("save_periodically", yarp::os::Value(false)).asBool();
    if (bufferConfig.save_periodically) {
        if (!(config.check("save_period") && config.find("save_period").isFloat64())) {
            yError() << LogPrefix << "save_period option not found or not valid";
            return false;
        }
        bufferConfig.save_period = config.find("save_period").asFloat64();
        if (config.check("data_threshold") && config.find("data_threshold").isInt32()) {
            bufferConfig.data_threshold = config.find("data_threshold").asInt32();
        }
    }

    bufferConfig.auto_save = config.check("auto_save", yarp::os::Value(false)).asBool();
    bufferConfig.mat_file_version = matioCpp::FileVersion::MAT7_3;
    if (!(bufferConfig.auto_save || bufferConfig.save_periodically)) {
        yError() << LogPrefix
                 << "Both auto_save and save_periodically are false, nothing would be saved";
        return false;
    }

    saveBufferManagerConfiguration =
        config.check("saveBufferManagerConfiguration", yarp::os::Value(false)).asBool();

    deliveryConfig.mode = hde::event_utils::DeliveryMode::NonBlocking;
    deliveryConfig.queueSize = 100;
    deliveryConfig.stopGracePeriod = std::chrono::seconds(2);
    return hde::yarp_utils::parseDeliveryConfig(config, deliveryConfig, LogPrefix);
}

bool IWearLoggerObserver::Impl::configure(const WearableFrame& frame)
{
    bool ok = true;
    forEachSensorList(
        *metadata, frame, [&](sensor::SensorType, const auto& infos, const auto& samples) {
            for (std::size_t i = 0; i < infos.size() && i < samples.size(); ++i) {
                const auto name = logging::toMatlabChannelName(infos[i].name);
                const auto size =
                    logging::packWithStatus(samples[i].status, samples[i].value).size();
                ok = ok && bufferManager.addChannel({name, {size, 1}});
            }
        });
    forEachSensorList(*metadata, channels, [](sensor::SensorType, const auto& infos, auto& list) {
        list.clear();
        for (const auto& info : infos) {
            const auto name = logging::toMatlabChannelName(info.name);
            list.push_back({name, name + SequenceNumberSuffix, 0});
        }
    });
    return ok && bufferManager.configure(bufferConfig);
}

void IWearLoggerObserver::Impl::log(const WearableFrame& frame)
{
    if (configurationFailed) {
        return;
    }
    if (!configured) {
        if (!configure(frame)) {
            yError() << LogPrefix << "Failed to configure the buffer manager, nothing is logged";
            configurationFailed = true;
            return;
        }
        configured = true;
    }

    forEachSensorList(channels, frame, [this](sensor::SensorType, auto& list, const auto& samples) {
        for (std::size_t i = 0; i < list.size() && i < samples.size(); ++i) {
            const auto& sample = samples[i];
            if (sample.status == sensor::SensorStatus::WaitingForFirstRead
                || sample.timestamp.sequenceNumber == list[i].lastSequenceNumber) {
                continue;
            }
            list[i].lastSequenceNumber = sample.timestamp.sequenceNumber;
            bufferManager.push_back(logging::packWithStatus(sample.status, sample.value),
                                    sample.timestamp.time,
                                    list[i].name);
            bufferManager.push_back(
                std::vector<double>{static_cast<double>(sample.timestamp.sequenceNumber)},
                sample.timestamp.time,
                list[i].sequenceNumberName);
        }
    });
}

bool IWearLoggerObserver::Impl::save()
{
    if (!configured) {
        return true;
    }
    configured = false;

    if (!bufferConfig.auto_save) {
        bufferManager.saveToFile();
    }
    if (saveBufferManagerConfiguration) {
        const auto config = bufferManager.getBufferConfig();
        return bufferConfigToJson(config, config.path + "bufferConfig" + config.filename + ".json");
    }
    return true;
}

IWearLoggerObserver::IWearLoggerObserver()
    : m_pImpl(std::make_unique<Impl>())
{}

IWearLoggerObserver::~IWearLoggerObserver()
{
    close();
}

bool IWearLoggerObserver::open(yarp::os::Searchable& config)
{
    return m_pImpl->loadSettings(config);
}

bool IWearLoggerObserver::close()
{
    detachAll();
    return m_pImpl->save();
}

bool IWearLoggerObserver::attachAll(const yarp::dev::PolyDriverList& driverList)
{
    if (driverList.size() != 1 || !driverList[0] || !driverList[0]->poly) {
        yError() << LogPrefix << "This device accepts exactly one attached PolyDriver";
        return false;
    }
    if (m_pImpl->consumer) {
        yError() << LogPrefix << "A PolyDriver is already attached";
        return false;
    }

    IWearObservable* observable = nullptr;
    if (!driverList[0]->poly->view(observable) || !observable) {
        yError() << LogPrefix << "Failed to view the IWearObservable interface from the PolyDriver";
        return false;
    }

    m_pImpl->metadata = &observable->getWearableMetadata();
    m_pImpl->consumer = std::make_unique<WearableFrameConsumer>(
        [this](const WearableFrame& frame) { m_pImpl->log(frame); }, m_pImpl->deliveryConfig);
    if (m_pImpl->consumer->start(*observable) != RegistrationResult::Registered) {
        yError() << LogPrefix << "Failed to register to the IWearObservable interface";
        m_pImpl->consumer.reset();
        return false;
    }
    return true;
}

bool IWearLoggerObserver::detachAll()
{
    // After stop() no frame is being logged, so the buffers can be saved safely
    if (m_pImpl->consumer) {
        m_pImpl->consumer->stop();
        m_pImpl->consumer.reset();
    }
    return true;
}
