#include "px4_multirotor_controller/common/control_feedback.h"
#include "px4_multirotor_controller/uav/flight_state.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "px4_multirotor_controller/common/sensor_checks.h"
#include "px4_multirotor_controller/drone_controller.h"

namespace px4_multirotor_controller {
namespace {
using ::state_machine::adt::Enter;
using ::state_machine::adt::Stay;

uint32_t diagnosticId(FlightCommand command) {
    switch (command) {
        case FlightCommand::Takeoff: return event_type::TAKEOFF_REQUESTED;
        case FlightCommand::Land: return event_type::LANDING_REQUESTED;
        case FlightCommand::Hover: return event_type::HOVER_REQUESTED;
        case FlightCommand::Track: return event_type::TRAJECTORY_TRACKING_REQUESTED;
    }
    return event_type::UNKNOWN;
}
constexpr std::array<FlightSignal, 19> kSafetyOrder = {
    FlightSignal::VrpnPoseInvalid, FlightSignal::LocalPoseInvalid,
    FlightSignal::MocapGrossBounds, FlightSignal::LocalGrossBounds,
    FlightSignal::VrpnJump, FlightSignal::LocalJump,
    FlightSignal::AlignedPoseError, FlightSignal::TimeoutVrpnPose,
    FlightSignal::Geofence, FlightSignal::VelocityXY, FlightSignal::VelocityZ,
    FlightSignal::SaturationXY, FlightSignal::SaturationZ, FlightSignal::EstimateUnusable,
    FlightSignal::TimeoutEstimate, FlightSignal::TimeoutLocalPosition,
    FlightSignal::TimeoutLocalVelocity, FlightSignal::TimeoutImu, FlightSignal::TimeoutFcuState};

}  // namespace

FlightSpec::Time FlightRuntime::asClock(double seconds) {
    return FlightSpec::Time(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(seconds)));
}

FlightRuntime::FlightRuntime(DroneController& controller)
    : controller_(controller), health_(controller), debug_(controller),
      state_(SelfCheckState(controller), asClock(controller.intervalTime())),
      entered_with_monotonic_clock_(controller.getSensorData().current_monotonic_s > 0.0),
      entered_domain_s_(controller.getCurrentTime()) {
    state_.dispatch(FlightEnter{});
}

bool FlightRuntime::postCommand(FlightCommand command) {
    std::lock_guard<std::mutex> lock(commands_mutex_);
    // An abort immediately retires any outstanding ARM, including when the
    // command FIFO is full and the caller must retry delivery of Land.
    if (command == FlightCommand::Land) controller_.revokeGroundArm();
    if (pending_commands_.size() >= 4096)
        return false;
    pending_commands_.push_back(command);
    return true;
}

void FlightRuntime::emitSignal(FlightSignal signal) {
    signals_.push_back(signal);
    diagnostic_events_.push_back(static_cast<uint32_t>(signal));
}

void FlightRuntime::onFreshImu() {
    // The input owner invokes this once per delivered IMU; the real signals
    // join the same turn's health facts, without an empty-turn edge latch.
    health_.onFreshImu(signals_);
}

bool FlightRuntime::hasCommand(FlightCommand command) const {
    return std::find(commands_.begin(), commands_.end(), command) != commands_.end();
}

bool FlightRuntime::hasSignal(FlightSignal signal) const {
    return std::find(signals_.begin(), signals_.end(), signal) != signals_.end();
}

void FlightRuntime::selectSignal(FlightSignal signal) {
    const auto it = std::find(signals_.begin(), signals_.end(), signal);
    selected_signal_ = static_cast<size_t>(std::distance(signals_.begin(), it));
}

bool FlightRuntime::hasAnySafetySignal() const {
    for (const auto signal : kSafetyOrder) {
        if (hasSignal(signal)) {
            return true;
        }
    }
    return false;
}

std::optional<FlightSpec::Outcome> FlightRuntime::normalPreemption() {
    for (const auto signal : kSafetyOrder) {
        if (hasSignal(signal)) {
            selectSignal(signal);
            safety_preempted_ = true;
            const auto& ev = health_.lastSafetyTrigger();
            controller_.logError(
                "[FlightRuntime] Emergency Landing triggered: signal=%u reason=%s "
                "measured=%.4f threshold=%.4f dt_s=%.4f",
                static_cast<unsigned>(signal),
                ev.triggered ? ev.reason.c_str() : "flight_signal",
                ev.measured, ev.threshold, ev.dt_s);
            return FlightSpec::Outcome{Enter{LandingState(controller_)}};
        }
    }
    if (hasCommand(FlightCommand::Land)) {
        selected_command_ = true;
        return FlightSpec::Outcome{Enter{LandingState(controller_)}};
    }
    return std::nullopt;
}

std::optional<FlightSpec::Outcome> FlightRuntime::takeoffPreemption() {
    return normalPreemption();
}

bool FlightRuntime::update() {
    commands_.clear();
    bool more_commands = false;
    bool pending_land = false;
    uint64_t arm_generation;
    const auto checked_at = GroundArmAuthorization::Clock::now();
    {
        std::lock_guard<std::mutex> lock(commands_mutex_);
        const size_t take = std::min<size_t>(64, pending_commands_.size());
        for (size_t i = 0; i < take; ++i) {
            commands_.push_back(pending_commands_.front());
            pending_commands_.pop_front();
        }
        more_commands = !pending_commands_.empty();
        arm_generation = controller_.groundArmGeneration();
        pending_land = more_commands && std::find(pending_commands_.begin(), pending_commands_.end(),
                                                   FlightCommand::Land) != pending_commands_.end();
    }
    const size_t fresh_imu_signals = signals_.size();
    signals_.insert(signals_.end(), deferred_signals_.begin(), deferred_signals_.end());
    deferred_signals_.clear();
    diagnostic_events_.clear();
    for (const auto command : commands_) diagnostic_events_.push_back(diagnosticId(command));
    selected_signal_.reset();
    selected_command_ = false;
    safety_preempted_ = false;

    health_.onTick();                         // HEALTH, using the previous setpoint
    for (size_t i = 0; i < fresh_imu_signals; ++i)
        diagnostic_events_.push_back(static_cast<uint32_t>(signals_[i]));
    const size_t control_signal_start = signals_.size();
    const size_t effects_before_leaf = controller_.flightEffects().size();
    state_.dispatch(FlightTick{});            // active CONTROL leaf
    auto choice = state_.dispatch(FlightChoose{}, *this);
    const bool transitioned = !std::holds_alternative<Stay>(choice);
    if (std::holds_alternative<TakeoffArmRequestState>(state_.state())) {
        const auto has_positive_arm = [&] {
            const auto& effects = controller_.flightEffects();
            return std::any_of(
                effects.begin() + static_cast<std::ptrdiff_t>(effects_before_leaf),
                effects.end(), [](const FlightEffect& effect) {
                    const auto* request = std::get_if<FlightArmRequest>(&effect);
                    return request && request->arm;
                });
        };
        if (transitioned || pending_land) {
            if (has_positive_arm()) {
                controller_.logWarn(
                    "[FlightRuntime] Discarded positive ARM request before dispatch "
                    "(transitioned=%d pending_land=%d)",
                    transitioned ? 1 : 0, pending_land ? 1 : 0);
            }
            controller_.revokeGroundArm();
            controller_.discardGroundArmEffects(effects_before_leaf);
        } else {
            // FlightChoose accepted all ground predicates for this turn. Bound the
            // remaining lease to the evidence itself, even if the owner stops running.
            const auto remaining = health_.groundAdmissionRemaining();
            if (remaining && *remaining > 0.0) {
                using Clock = GroundArmAuthorization::Clock;
                controller_.authorizeGroundArmEffects(effects_before_leaf, arm_generation,
                    checked_at + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(*remaining)));
            } else {
                if (has_positive_arm()) {
                    controller_.logWarn(
                        "[FlightRuntime] Discarded positive ARM request before dispatch: "
                        "ground admission lease unavailable (remaining=%.4f s)",
                        remaining ? *remaining : -1.0);
                }
                controller_.revokeGroundArm();
                controller_.discardGroundArmEffects(effects_before_leaf);
            }
        }
    }
    if (transitioned) {
        if (!selected_signal_ && !selected_command_) diagnostic_events_.push_back(0);
        const bool entering_landing = std::holds_alternative<Enter<LandingState>>(choice);
        if (entering_landing || safety_preempted_) {
            controller_.stripPreemptedLeafEffects(effects_before_leaf, safety_preempted_);
        }
        {
            // Never allow stale queued Track commands from an earlier phase (even beyond the
            // 64-command turn batch) to survive a state transition and trigger Custom1 later.
            std::lock_guard<std::mutex> lock(commands_mutex_);
            const bool aborted_arm = std::holds_alternative<TakeoffArmRequestState>(state_.state()) &&
                                     std::holds_alternative<Enter<SelfCheckState>>(choice);
            pending_commands_.erase(std::remove_if(pending_commands_.begin(), pending_commands_.end(),
                [aborted_arm](FlightCommand cmd) {
                    return cmd == FlightCommand::Track || (aborted_arm && cmd == FlightCommand::Takeoff);
                }), pending_commands_.end());
            more_commands = !pending_commands_.empty();
        }
        state_.dispatch(FlightExit{});
        entered_with_monotonic_clock_ = controller_.getSensorData().current_monotonic_s > 0.0;
        entered_domain_s_ = controller_.getCurrentTime();
        state_.apply(std::move(choice), asClock(controller_.intervalTime()));
        state_.dispatch(FlightEnter{});
    } else {
        const bool hover_override = hasCommand(FlightCommand::Hover);
        for (const auto command : commands_) {
            if (hover_override && command == FlightCommand::Track) {
                continue;
            }
            state_.dispatch(command);
        }
        if (hover_override) {
            controller_.clearCustom1Request();
        }
    }
    // Unconsumed events generated by CONTROL were deferred by the old engine
    // for one turn; events from HEALTH were not.
    for (size_t i = control_signal_start; i < signals_.size(); ++i)
        if (!selected_signal_ || *selected_signal_ != i) deferred_signals_.push_back(signals_[i]);
    // The old owner handled a remaining batch, a deferred completion, and the
    // newly entered state's next turn without waiting for another input.
    debug_.onTick();                          // DEBUG, after the transition
    signals_.clear();
    return transitioned || more_commands || !deferred_signals_.empty();
}

double FlightRuntime::entryDeadline(double seconds, bool strict) const {
    using Duration = std::chrono::steady_clock::duration;
    auto delta = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(seconds));
    const double represented = std::chrono::duration<double>(delta).count();
    if (represented < seconds || (strict && represented == seconds))
        delta += Duration{1};
    const auto target = state_.entered_at() + delta;
    if (entered_with_monotonic_clock_) {
        if (controller_.getSensorData().current_monotonic_s > 0.0) {
            const auto mono_now = asClock(controller_.getSensorData().current_monotonic_s);
            const double remaining =
                target > mono_now ? std::chrono::duration<double>(target - mono_now).count() : 0.0;
            return remaining > 0.0 ? controllerDueAt(controller_.getCurrentTime(), remaining)
                                   : controller_.getCurrentTime();
        }
        const auto domain_target = asClock(entered_domain_s_) + delta;
        double due = std::chrono::duration<double>(domain_target.time_since_epoch()).count();
        if (asClock(due) < domain_target)
            due = std::nextafter(due + std::chrono::duration<double>(Duration{1}).count(),
                                 std::numeric_limits<double>::infinity());
        return due;
    }
    double due = std::chrono::duration<double>(target.time_since_epoch()).count();
    if (asClock(due) < target)
        due = std::nextafter(due + std::chrono::duration<double>(Duration{1}).count(),
                             std::numeric_limits<double>::infinity());
    return due;
}

std::optional<double> FlightRuntime::nextWake() const {
    auto due = earlierDeadline(health_.nextWake(), debug_.nextWake());
    std::visit([&](const auto& state) {
        using S = std::decay_t<decltype(state)>;
        if constexpr (!std::is_same_v<S, ReadyState>)
            due = earlierDeadline(due, state.nextWake());
        if constexpr (std::is_same_v<S, TakeoffInitState> ||
                      std::is_same_v<S, TakeoffOffboardRequestState> ||
                      std::is_same_v<S, TakeoffArmRequestState>) {
            due = earlierDeadline(due, entryDeadline(10.0, true));
        } else if constexpr (std::is_same_v<S, TakeoffAscendingState>) {
            if (const auto timeout = state.timeoutAfterEntry())
                due = earlierDeadline(due, entryDeadline(*timeout, true));
        }
    }, state_.state());
    return due;
}

std::optional<uint64_t> FlightRuntime::nextWakeNs() const {
    std::optional<uint64_t> due;
    const auto include_ns = [&](std::optional<uint64_t> candidate) {
        if (candidate && (!due || *candidate < *due)) due = candidate;
    };
    const auto include_sec = [&](std::optional<double> candidate) {
        if (candidate) include_ns(controllerClockWakeNs(*candidate));
    };
    include_sec(health_.nextWake());
    include_sec(debug_.nextWake());
    std::visit([&](const auto& state) {
        using S = std::decay_t<decltype(state)>;
        if constexpr (std::is_same_v<S, Custom1State>) {
            include_ns(state.nextWakeNs());
        } else if constexpr (!std::is_same_v<S, ReadyState>) {
            include_sec(state.nextWake());
        }
        if constexpr (std::is_same_v<S, TakeoffInitState> ||
                      std::is_same_v<S, TakeoffOffboardRequestState> ||
                      std::is_same_v<S, TakeoffArmRequestState>) {
            include_sec(entryDeadline(10.0, true));
        } else if constexpr (std::is_same_v<S, TakeoffAscendingState>) {
            if (const auto timeout = state.timeoutAfterEntry())
                include_sec(entryDeadline(*timeout, true));
        }
    }, state_.state());
    return due;
}

std::chrono::steady_clock::duration FlightRuntime::elapsed() const {
    if (entered_with_monotonic_clock_) {
        if (controller_.getSensorData().current_monotonic_s > 0.0) {
            return asClock(controller_.getSensorData().current_monotonic_s) - state_.entered_at();
        }
        return asClock(controller_.getCurrentTime()) - asClock(entered_domain_s_);
    }
    return asClock(controller_.getCurrentTime()) - state_.entered_at();
}

const HealthMonitorState::PositionDistance& FlightRuntime::positionDistance() const {
    return health_.positionDistance();
}

const HealthMonitorState::SafetyTriggerEvidence& FlightRuntime::lastSafetyTrigger() const {
    return health_.lastSafetyTrigger();
}

bool FlightRuntime::isLocalPositionFaulted() const {
    return health_.isLocalPositionFaulted();
}

uint64_t FlightRuntime::mocapStampAnomalyCount() const {
    return health_.mocapStampAnomalyCount();
}

uint64_t FlightRuntime::localStampAnomalyCount() const {
    return health_.localStampAnomalyCount();
}

FlightState FlightRuntime::flightState() const {
    return std::visit([](const auto& state) {
        using S = std::decay_t<decltype(state)>;
        if constexpr (std::is_same_v<S, SelfCheckState>) return FlightState::SelfCheck;
        else if constexpr (std::is_same_v<S, ReadyState>) return FlightState::Ready;
        else if constexpr (std::is_same_v<S, TakeoffInitState>) return FlightState::TakeoffInit;
        else if constexpr (std::is_same_v<S, TakeoffOffboardRequestState>) return FlightState::TakeoffOffboardRequest;
        else if constexpr (std::is_same_v<S, TakeoffArmRequestState>) return FlightState::TakeoffArmRequest;
        else if constexpr (std::is_same_v<S, TakeoffAscendingState>) return FlightState::TakeoffAscending;
        else if constexpr (std::is_same_v<S, HoverState>) return FlightState::Hover;
        else if constexpr (std::is_same_v<S, Custom1State>) return FlightState::Custom1;
        else return FlightState::Landing;
    }, state_.state());
}

bool FlightRuntime::groundInputsReady() const {
    const auto& sensor = controller_.getSensorData();
    const auto backend = controller_.getConfig().tracking_backend;
    xgc2_math::control::Se3State feedback;
    return !hasAnySafetySignal() &&
           sensor_checks::areSensorsReady(sensor, backend) &&
           (!trackingUsesFusedEstimate(backend) || readControlFeedback(sensor, backend, feedback)) &&
           !health_.isPoseTimedOut() && !health_.isFcuStateTimedOut() &&
           health_.isCalibratedImuFresh() && health_.isAlignedPoseConsistentAndFresh();
}

FlightSpec::Outcome FlightSpec::handle(SelfCheckState&, const FlightChoose&, FlightRuntime& rt) {
    if (rt.groundInputsReady()) return Enter{ReadyState(rt.controller_)};
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(ReadyState&, const FlightChoose&, FlightRuntime& rt) {
    const auto& sensor = rt.controller_.getSensorData();
    const auto backend = rt.controller_.getConfig().tracking_backend;
    if (sensor_checks::isAirborne(sensor, backend)) return Enter{LandingState(rt.controller_)};
    if (!rt.groundInputsReady()) return Enter{SelfCheckState(rt.controller_)};
    if (rt.hasCommand(FlightCommand::Takeoff)) {
        rt.selected_command_ = true;
        rt.health_.resetSafetyLatches();
        return Enter{TakeoffInitState(rt.controller_)};
    }
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(TakeoffInitState&, const FlightChoose&, FlightRuntime& rt) {
    if (auto preemption = rt.takeoffPreemption()) return std::move(*preemption);
    if (sensor_checks::isFcuArmed(rt.controller_.getSensorData())) return Enter{ReadyState(rt.controller_)};
    if (rt.hasSignal(FlightSignal::AltctlReady)) {
        rt.selectSignal(FlightSignal::AltctlReady);
        return Enter{TakeoffOffboardRequestState(rt.controller_)};
    }
    if (std::chrono::duration<double>(rt.elapsed()).count() > 10.0) return Enter{LandingState(rt.controller_)};
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(TakeoffOffboardRequestState&, const FlightChoose&, FlightRuntime& rt) {
    if (auto preemption = rt.takeoffPreemption()) return std::move(*preemption);
    if (sensor_checks::isFcuArmed(rt.controller_.getSensorData())) return Enter{ReadyState(rt.controller_)};
    if (rt.hasSignal(FlightSignal::OffboardReady)) {
        rt.selectSignal(FlightSignal::OffboardReady);
        return Enter{TakeoffArmRequestState(rt.controller_)};
    }
    if (std::chrono::duration<double>(rt.elapsed()).count() > 10.0) return Enter{LandingState(rt.controller_)};
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(TakeoffArmRequestState& arm, const FlightChoose&, FlightRuntime& rt) {
    if (auto preemption = rt.takeoffPreemption()) return std::move(*preemption);
    const auto& sensor = rt.controller_.getSensorData();
    if (arm.offboardSessionLost() || (!sensor.fcu_armed && !sensor_checks::isOffboardMode(sensor))) {
        // A later OFFBOARD or armed report cannot resume an aborted ground sequence.
        rt.safety_preempted_ = true;
        return Enter{SelfCheckState(rt.controller_)};
    }
    if (!rt.groundInputsReady()) {
        // The leaf may have enqueued an ARM retry on this same turn. Retire it
        // before effect delivery and require a new takeoff request after recovery.
        rt.safety_preempted_ = true;
        if (sensor_checks::isFcuArmed(rt.controller_.getSensorData()))
            return Enter{LandingState(rt.controller_)};
        return Enter{SelfCheckState(rt.controller_)};
    }
    if (rt.hasSignal(FlightSignal::ArmReady)) {
        rt.selectSignal(FlightSignal::ArmReady);
        return Enter{TakeoffAscendingState(rt.controller_)};
    }
    if (std::chrono::duration<double>(rt.elapsed()).count() > 10.0) return Enter{LandingState(rt.controller_)};
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(TakeoffAscendingState&, const FlightChoose&, FlightRuntime& rt) {
    if (auto preemption = rt.takeoffPreemption()) return std::move(*preemption);
    if (rt.hasCommand(FlightCommand::Hover)) {
        rt.controller_.clearHandoffHoverPosition();
        rt.selected_command_ = true;
        return Enter{HoverState(rt.controller_)};
    }
    if (rt.hasSignal(FlightSignal::AltitudeReached)) {
        rt.selectSignal(FlightSignal::AltitudeReached);
        return Enter{HoverState(rt.controller_)};
    }
    if (rt.hasSignal(FlightSignal::TakeoffTimeout)) {
        rt.selectSignal(FlightSignal::TakeoffTimeout);
        return Enter{LandingState(rt.controller_)};
    }
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(HoverState&, const FlightChoose&, FlightRuntime& rt) {
    if (auto normal = rt.normalPreemption()) return std::move(*normal);
    if (rt.hasCommand(FlightCommand::Hover)) {
        rt.controller_.clearCustom1Request();
        rt.selected_command_ = true;
        return Stay{};
    }
    if (rt.hasCommand(FlightCommand::Track)) {
        rt.selected_command_ = true;
        return Enter{Custom1State(rt.controller_)};
    }
    if (rt.controller_.custom1Requested())
        return Enter{Custom1State(rt.controller_)};
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(Custom1State&, const FlightChoose&, FlightRuntime& rt) {
    if (auto normal = rt.normalPreemption()) return std::move(*normal);
    if (rt.hasCommand(FlightCommand::Hover)) {
        rt.selected_command_ = true;
        return Enter{HoverState(rt.controller_)};
    }
    if (rt.hasSignal(FlightSignal::ReferenceFinished)) {
        rt.selectSignal(FlightSignal::ReferenceFinished);
        return Enter{HoverState(rt.controller_)};
    }
    return Stay{};
}

FlightSpec::Outcome FlightSpec::handle(LandingState&, const FlightChoose&, FlightRuntime& rt) {
    if (rt.hasSignal(FlightSignal::Touchdown)) {
        rt.selectSignal(FlightSignal::Touchdown);
        return Enter{SelfCheckState(rt.controller_)};
    }
    return Stay{};
}

}  // namespace px4_multirotor_controller
