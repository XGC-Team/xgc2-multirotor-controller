#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <variant>

namespace px4_multirotor_controller {

// Actual ordered outputs of one controller turn. Values are consumed by the
// ROS and native edges after the turn, just as the previous output events were.
struct FlightSetpoint { double timestamp; };
struct FlightAttitude { double timestamp; };
enum class ArmIntentSource : uint8_t { Other, ReadyEntry, LandingTouchdown };
// A queued ARM is valid only in its originating admission epoch and only while
// its authorization lease remains unexpired and unrevoked. A default ticket denies.
struct GroundArmEpoch {
    std::atomic<uint64_t> generation{1};
};

struct GroundArmAuthorization {
    using Clock = std::chrono::steady_clock;
    std::weak_ptr<const GroundArmEpoch> epoch;
    uint64_t generation{0};
    Clock::time_point expires{};
    bool valid() const {
        const auto owner = epoch.lock();
        return owner && Clock::now() < expires &&
               owner->generation.load() == generation;
    }
};
struct FlightArmRequest {
    double timestamp;
    bool arm;
    ArmIntentSource source{ArmIntentSource::Other};
    GroundArmAuthorization authorization{};
};
struct FlightModeRequest { double timestamp; std::string mode; };
struct FlightNmpcRequest { double timestamp; uint64_t sequence; uint64_t generation; };
struct FlightReferenceActivation { double timestamp; };
struct FlightStatus { double timestamp; };
struct FlightSensorStats { double timestamp; };
struct FlightEvents { double timestamp; };
struct FlightTrackingError { double timestamp; };
struct FlightSensorDebug { double timestamp; };

using FlightEffect = std::variant<FlightSetpoint, FlightAttitude, FlightArmRequest,
                                  FlightModeRequest, FlightNmpcRequest,
                                  FlightReferenceActivation, FlightStatus,
                                  FlightSensorStats, FlightEvents,
                                  FlightTrackingError, FlightSensorDebug>;

}  // namespace px4_multirotor_controller
