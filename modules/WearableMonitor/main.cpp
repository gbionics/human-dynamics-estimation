// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

// Small test application: receives the frames of an iwear_observer_nwc_yarp client and prints,
// once per second, statistics per sensor type.
//
// Usage: wearable-monitor --dataPort <server port> [--startupTimeout <s>]

#include <Wearable/IWear/IWearObservable.h>
#include <hde/wearable_utils/WearableFrameConsumer.h>

#include <yarp/dev/PolyDriver.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/Network.h>
#include <yarp/os/Property.h>
#include <yarp/os/ResourceFinder.h>
#include <yarp/os/Time.h>

#include <atomic>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {
    std::atomic<bool> closing{false};

    void onSignal(int)
    {
        closing = true;
    }

    const char* typeName(wearable::sensor::SensorType type)
    {
        using T = wearable::sensor::SensorType;
        switch (type) {
            case T::Accelerometer:
                return "Accelerometer";
            case T::EmgSensor:
                return "EmgSensor";
            case T::Force3DSensor:
                return "Force3DSensor";
            case T::ForceTorque6DSensor:
                return "ForceTorque6DSensor";
            case T::FreeBodyAccelerationSensor:
                return "FreeBodyAccelerationSensor";
            case T::Gyroscope:
                return "Gyroscope";
            case T::Magnetometer:
                return "Magnetometer";
            case T::OrientationSensor:
                return "OrientationSensor";
            case T::PoseSensor:
                return "PoseSensor";
            case T::PositionSensor:
                return "PositionSensor";
            case T::SkinSensor:
                return "SkinSensor";
            case T::TemperatureSensor:
                return "TemperatureSensor";
            case T::Torque3DSensor:
                return "Torque3DSensor";
            case T::VirtualLinkKinSensor:
                return "VirtualLinkKinSensor";
            case T::VirtualJointKinSensor:
                return "VirtualJointKinSensor";
            case T::VirtualSphericalJointKinSensor:
                return "VirtualSphericalJointKinSensor";
            default:
                return "Invalid";
        }
    }

    struct ListStatistics
    {
        std::size_t sensors = 0;
        std::size_t updates = 0;
        std::size_t gaps = 0;
        std::size_t notOk = 0;
        std::vector<std::size_t> lastSequenceNumbers;
    };

    // Statistics of the frames received since the last print, updated by the frame callback
    class Statistics
    {
    public:
        void update(const wearable::WearableFrame& frame)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            ++m_frames;
            wearable::forEachSensorList(
                frame, [this](wearable::sensor::SensorType type, const auto& samples) {
                    if (samples.empty()) {
                        return;
                    }
                    auto& s = m_lists[type];
                    s.sensors = samples.size();
                    s.lastSequenceNumbers.resize(samples.size(), 0);
                    s.notOk = 0;
                    for (std::size_t i = 0; i < samples.size(); ++i) {
                        const auto sequenceNumber = samples[i].timestamp.sequenceNumber;
                        auto& last = s.lastSequenceNumbers[i];
                        if (sequenceNumber != last) {
                            if (last != 0 && sequenceNumber > last + 1) {
                                s.gaps += sequenceNumber - last - 1;
                            }
                            ++s.updates;
                            last = sequenceNumber;
                        }
                        if (samples[i].status != wearable::sensor::SensorStatus::Ok) {
                            ++s.notOk;
                        }
                    }
                });
        }

        std::string print(double elapsed)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            std::ostringstream out;
            out << std::fixed << std::setprecision(1) << "frames/s: " << m_frames / elapsed << "\n";
            for (auto& [type, s] : m_lists) {
                out << "  " << std::left << std::setw(32) << typeName(type)
                    << " sensors: " << s.sensors << "  updates/s: " << s.updates / elapsed
                    << "  gaps: " << s.gaps << "  not ok: " << s.notOk << "\n";
                s.updates = 0;
                s.gaps = 0;
            }
            m_frames = 0;
            return out.str();
        }

    private:
        std::mutex m_mutex;
        std::size_t m_frames = 0;
        std::map<wearable::sensor::SensorType, ListStatistics> m_lists;
    };
} // namespace

int main(int argc, char* argv[])
{
    yarp::os::Network network;
    yarp::os::ResourceFinder rf;
    rf.configure(argc, argv);

    if (!rf.check("dataPort")) {
        yError() << "Usage: wearable-monitor --dataPort <server port> [--startupTimeout <s>]";
        return EXIT_FAILURE;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    yarp::os::Property options;
    options.put("device", "iwear_observer_nwc_yarp");
    options.put("dataPort", rf.find("dataPort").asString());
    options.put("localPort", "/wearable-monitor/data:i");
    options.put("startupTimeout", rf.check("startupTimeout", yarp::os::Value(10.0)).asFloat64());

    yarp::dev::PolyDriver client;
    if (!client.open(options)) {
        yError() << "Failed to open the iwear_observer_nwc_yarp client";
        return EXIT_FAILURE;
    }

    wearable::IWearObservable* observable = nullptr;
    if (!client.view(observable) || !observable) {
        yError() << "The client does not implement IWearObservable";
        return EXIT_FAILURE;
    }

    Statistics statistics;
    wearable::WearableFrameConsumer consumer(
        [&statistics](const wearable::WearableFrame& frame) { statistics.update(frame); },
        hde::event_utils::DeliveryConfig::makeBlocking());
    if (consumer.start(*observable) != wearable::RegistrationResult::Registered) {
        yError() << "Failed to register to the client";
        return EXIT_FAILURE;
    }

    double lastPrint = yarp::os::Time::now();
    while (!closing) {
        yarp::os::Time::delay(1.0);
        const double now = yarp::os::Time::now();
        std::cout << statistics.print(now - lastPrint) << std::flush;
        lastPrint = now;
    }

    consumer.stop();
    client.close();
    return EXIT_SUCCESS;
}
