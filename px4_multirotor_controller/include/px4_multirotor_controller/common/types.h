#pragma once

#include <hover_thrust_estimator/common/types.h>

#include <Eigen/Dense>  // 用于 MpcTrajectoryState
#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "px4_multirotor_controller/common/time.h"
#include "px4_multirotor_controller/common/world_boundary.h"

namespace px4_multirotor_controller {

// ============ 业务相关类型ID定义 ============

// Custom1 跟踪策略。启动读一次，禁止用 SM 状态区分。
enum class TrackingBackend {
    PX4_LOCAL = 0,  // 世界系 PV/PVA 直通 mavros/setpoint_raw/local
    NMPC = 1,       // body-rate NMPC
    DFBC = 2,       // 几何 DFBC attitude-rate
    SMC = 3,  // PVA 有效时刻提升 + 滑模世界加速度，经 PositionTarget 交给 PX4
    PVA_SMC = 4,  // lifted position/velocity and feedforward plus v1 SMC acceleration
    PVA_PD = 5,
};

inline bool usesPairedPvaTracking(TrackingBackend backend) {
    return backend == TrackingBackend::PVA_SMC || backend == TrackingBackend::PVA_PD;
}

// Input choice is independent of the tracking strategy. Existing defaults are unchanged.
enum class FeedbackSource { RIGID_ESTIMATE, MAVROS_LOCAL };
enum class HoverThrustSource { EXTERNAL, INTERNAL };
enum class DfbcReferenceSource { TRAJECTORY_CACHE, PLANNER_SETPOINT };

// PX4_LOCAL only. Legacy is the historical receipt-time polynomial lift.
// ZeroOrderHold keeps the selected sample's p/v/a and does not integrate tau.
enum class Px4LocalLiftMode {
    Legacy = 0,
    ZeroOrderHold = 1,
};

inline bool trackingUsesFusedEstimate(TrackingBackend backend) {
    return backend == TrackingBackend::NMPC || backend == TrackingBackend::DFBC;
}

constexpr uint16_t kIgnorePxBit = 1u << 0;
constexpr uint16_t kIgnorePyBit = 1u << 1;
constexpr uint16_t kIgnorePzBit = 1u << 2;
constexpr uint16_t kIgnoreVxBit = 1u << 3;
constexpr uint16_t kIgnoreVyBit = 1u << 4;
constexpr uint16_t kIgnoreVzBit = 1u << 5;
constexpr uint16_t kIgnoreAfxBit = 1u << 6;
constexpr uint16_t kIgnoreAfyBit = 1u << 7;
constexpr uint16_t kIgnoreAfzBit = 1u << 8;
// MAVLink POSITION_TARGET_TYPEMASK_FORCE_SET: acceleration_or_force is a force.
constexpr uint16_t kForceBit = 1u << 9;
constexpr uint16_t kIgnoreYawBit = 1u << 10;
constexpr uint16_t kIgnoreYawRateBit = 1u << 11;
constexpr uint16_t kDefaultPvaLocalTypeMask = kIgnoreYawBit | kIgnoreYawRateBit;  // 3072
// SMC -> PX4/MAVROS: world acceleration only. Ignored position and velocity
// stop the FCU from adding a position/velocity PD loop. Yaw stays ignored.
// FORCE is clear, so acceleration_or_force is acceleration. Frame is local ENU.
constexpr uint16_t kSmcAccelerationTypeMask = kIgnorePxBit | kIgnorePyBit | kIgnorePzBit |
                                              kIgnoreVxBit | kIgnoreVyBit | kIgnoreVzBit |
                                              kIgnoreYawBit | kIgnoreYawRateBit;
static_assert(kSmcAccelerationTypeMask == 3135, "SMC acceleration type_mask");
static_assert((kSmcAccelerationTypeMask & kForceBit) == 0, "SMC acceleration is not a force");
constexpr uint16_t kHoverPositionVelocityTypeMask = 0b110111000000;
// Product controller PositionTarget (Custom1 / Hover / takeoff / land).
// Planner stays planning_period (~10 Hz). T27 a-hold lift fills Custom1.
// Not Adapter remote 10 Hz. Not nmpc/dfbc AttitudeTarget 100 Hz.
constexpr double kSensorHeartbeatTimeoutS = 2.5;
constexpr double kLocalSetpointPublishHz = 30.0;
constexpr double kLocalSetpointPublishInterval = 1.0 / kLocalSetpointPublishHz;

// 控制器配置参数
struct ControllerConfig {
    FeedbackSource feedback_source{FeedbackSource::RIGID_ESTIMATE};
    std::string pose_source{"simulation"};
    std::string vrpn_pose_topic{"pose"};
    struct HoverThrustParams {
        HoverThrustSource source{HoverThrustSource::EXTERNAL};
        hover_thrust_estimator::HoverThrustEstimatorConfig estimator{};
    } hover_thrust;
    double takeoff_altitude{1.5};  // 起飞目标高度（米）
    double ground_altitude_m{0.18};  // 着陆触地判定高度阈值（米，适配物理刚体标记静置高度）
    bool skip_takeoff_init_disarm{false};  // 是否跳过起飞初始化阶段的 DISARM 与 ALTCTL 安全门
    double planning_period{0.1};  // MPC 离散规划周期（秒），默认 10Hz

    TrackingBackend tracking_backend{TrackingBackend::PX4_LOCAL};
    Px4LocalLiftMode px4_local_lift{Px4LocalLiftMode::Legacy};
    uint16_t local_type_mask{kDefaultPvaLocalTypeMask};

    // Manuscript illustration values from computeSmcTracking. Not a vehicle bound.
    struct SmcParams {
        double k1{0.5};
        double k2{0.5};
        double boundary_layer{0.01};
        std::optional<Eigen::Vector3d> k1_vec;
        std::optional<Eigen::Vector3d> k2_vec;
        std::optional<Eigen::Vector3d> boundary_layer_vec;

        double k1Axis(int axis) const {
            return k1_vec ? (*k1_vec)[axis] : k1;
        }
        double k2Axis(int axis) const {
            return k2_vec ? (*k2_vec)[axis] : k2;
        }
        double boundaryLayerAxis(int axis) const {
            return boundary_layer_vec ? (*boundary_layer_vec)[axis] : boundary_layer;
        }
    } smc;

    struct PdParams {
        Eigen::Vector3d kp{Eigen::Vector3d::Zero()};
        Eigen::Vector3d kd{Eigen::Vector3d::Zero()};
        bool hold_reference{false};
    } pd;

    // ========== 偏航角控制开关与参考平滑器 ==========
    bool enable_yaw_control{false};  // 是否启用偏航角控制（false=忽略偏航角）
    struct YawSmootherParams {
        double max_rate_rad_s{0.6};        // V > 0 (rad/s)
        double max_accel_rad_s2{1.0};      // A > 0 (rad/s^2)
        double hover_target_yaw_rad{0.0};  // Hover local ENU target heading (rad)
        bool publish_yaw_rate{false};      // false = angle-only (IGNORE_YAW_RATE set)
        double max_step_dt_s{0.5};         // discontinuity guard preventing catch-up bursts
    } yaw_smoother;

    // ========== DFBC 几何 attitude-rate 策略参数 ==========
    struct DfbcParams {
        DfbcReferenceSource reference_source{DfbcReferenceSource::TRAJECTORY_CACHE};
        Eigen::Vector3d position_natural_frequency{Eigen::Vector3d(2.0, 2.0, 2.2)};
        Eigen::Vector3d position_damping_ratio{Eigen::Vector3d(0.9, 0.9, 1.0)};
        Eigen::Vector3d velocity_integral_gain{Eigen::Vector3d::Zero()};
        Eigen::Vector3d velocity_integral_limit{Eigen::Vector3d::Zero()};
        double tilt_gain{6.0};
        double tilt_rate_damping{1.0};
        double yaw_gain{0.3};
        double yaw_rate_damping{0.2};
        bool use_body_rate_feedforward{true};
        bool acceleration_correction_enabled{false};
        Eigen::Vector3d acceleration_correction_gain{Eigen::Vector3d(0.35, 0.35, 0.0)};
        Eigen::Vector3d acceleration_correction_limit{Eigen::Vector3d(2.0, 2.0, 0.0)};
        double acceleration_correction_filter_tau{0.0};
        double acceleration_measurement_timeout{0.05};
        double log_period{1.0};
    } dfbc;

    // ========== UAV NMPC 后端参数 ==========
    struct UavNmpcParams {
        double control_period{0.01};
        double prediction_horizon{1.0};
        double body_rate_time_constant{0.08};
        double gravity{9.8066};
        double hover_thrust_ratio{0.5};
        double min_hover_thrust{0.05};
        double max_hover_thrust{0.95};
        double normalized_thrust_min{0.1};
        double normalized_thrust_max{0.9};
        double max_roll_pitch_body_rate{3.4906585};
        double max_yaw_body_rate{0.8726646};
        double max_roll_pitch_angular_acceleration{15.0};
        double max_yaw_angular_acceleration{2.0};
        // Simulation starting point. Flight tuning requires causality bags.
        Eigen::Vector3d angular_acceleration_weight{Eigen::Vector3d(0.04, 0.04, 2.25)};
        bool hover_thrust_enabled{false};
        double hover_thrust_timeout{0.5};
        double solve_timeout{0.03};
        double result_timeout{0.1};
        double plan_hover_xy_tol{1.0};
        double plan_hover_z_tol{1.0};
        double reference_start_delay{0.2};
        double reference_duration{60.0};
        double reference_radius{3.0};
        double reference_line_speed{1.0};
        double reference_height{3.0};
        double reference_z_amplitude{0.0};
        double reference_z_frequency{0.5};
        double reference_entry_duration{5.0};
        int reference_analytic_type{9};
        double reference_torus_omega{0.3};
        double reference_torus_scale{2.0};

        bool enable_timing_log{true};
        double log_period{1.0};
    } nmpc;

    // 安全检查限制
    struct SafetyLimits {
        // 传感器超时阈值（秒）
        double timeout_local_pos{1.0};
        double timeout_local_velocity{1.0};
        double timeout_imu{1.5};
        double timeout_state{2.0};

        // 位置跳变检测（安全检查）
        double position_jump_threshold{1.0};  // 位置跳变阈值（米）

        // 通信质量阈值
        double max_dt_local_pos{0.2};  // 最大帧间隔（秒）
        double max_dt_local_velocity{0.2};
        double max_dt_imu{0.1};
        double max_dt_state{0.5};

        double max_jitter_local_pos{0.05};  // 最大抖动（秒）
        double max_jitter_local_velocity{0.05};
        double max_jitter_imu{0.02};
        double max_jitter_state{0.1};

        // Explicit current Experiment boundary; unset is not a made-up site.
        std::optional<WorldBoundary> world_boundary;
        bool require_control_velocity_bounds{false};

        // Configurable pose staleness timeout (s), mocap gross arena box, and
        // aligned local-vision pairing thresholds.
        double pose_stale_timeout_s{2.0};
        WorldControlBounds mocap_gross_bounds{-100.0, 100.0, -50.0, 50.0, -5.0, 10.0};
        double localization_delay_s{0.0};
        double max_aligned_position_error_m{0.70};
        double max_aligned_yaw_error_rad{45.0 * 3.14159265358979323846 / 180.0};
        int aligned_pose_error_persist_count{2};
        double aligned_pose_error_persist_s{0.500};
        double max_pairing_gap_s{0.100};
        double ground_alignment_max_lag_s{0.500};
        double paired_local_pv_timeout_s{0.50};
        double paired_pva_reference_grace_periods{3.0};
        double max_paired_pva_dropout_s{0.50};

        // 速度限制（m/s）
        double max_velocity_xy{5.0};
        double max_velocity_z{2.0};

        // 控制饱和限幅（Custom1 指令限幅，m/s²）与独立紧急保护阈值（HealthMonitor，m/s²）
        double acc_saturation_xy{6.0};
        double acc_saturation_z{4.5};
        double emergency_acc_xy{10.0};
        double emergency_acc_z{8.0};

        double emergencyAccXy() const {
            return std::max(emergency_acc_xy, acc_saturation_xy);
        }
        double emergencyAccZ() const {
            return std::max(emergency_acc_z, acc_saturation_z);
        }

        // 状态估计不可用需要持续多久才触发安全事件（秒）
        double state_estimate_unusable_trip_delay{0.15};
    } safety;
};

// 状态类型ID常量（业务相关，定义飞行状态）
// 使用 constexpr 保证编译时常量
namespace state_type {
constexpr uint32_t HealthMonitor = 100;  // 并行健康检查逻辑状态
constexpr uint32_t DebugMonitor = 101;   // 并行调试/观测输出逻辑状态

// 启动序列状态
constexpr uint32_t SelfCheck = 1;  // 自检中
constexpr uint32_t Ready = 2;      // 就绪
constexpr uint32_t Normal = 8;     // 正常飞行父状态

// 起飞序列状态
constexpr uint32_t TakeoffInit = 3;             // 起飞初始化
constexpr uint32_t TakeoffOffboardRequest = 4;  // 请求OFFBOARD模式
constexpr uint32_t TakeoffArmRequest = 5;       // 请求ARM解锁
constexpr uint32_t TakeoffAscending = 6;        // 上升中
constexpr uint32_t Takeoff = 10;                // 起飞父状态

// 飞行状态
constexpr uint32_t Hover = 7;    // 悬停
constexpr uint32_t Landing = 9;  // 降落

// 特殊状态
constexpr uint32_t Custom1 = 11;  // 自定义状态1
}  // namespace state_type

// The active flight leaf, as seen by controller consumers.
enum class FlightState : uint32_t {
    SelfCheck = state_type::SelfCheck,
    Ready = state_type::Ready,
    TakeoffInit = state_type::TakeoffInit,
    TakeoffOffboardRequest = state_type::TakeoffOffboardRequest,
    TakeoffArmRequest = state_type::TakeoffArmRequest,
    TakeoffAscending = state_type::TakeoffAscending,
    Hover = state_type::Hover,
    Landing = state_type::Landing,
    Custom1 = state_type::Custom1,
};

namespace region_type {
constexpr uint32_t HEALTH = 1;
constexpr uint32_t CONTROL = 2;
constexpr uint32_t DEBUG = 3;
}  // namespace region_type

// 事件类型ID常量（业务相关，定义具体事件）
// 使用 constexpr 保证编译时常量
namespace event_type {
// 未知事件
constexpr uint32_t UNKNOWN = 0;

// 外部输入事件
constexpr uint32_t TAKEOFF_REQUESTED = 1;
constexpr uint32_t LANDING_REQUESTED = 2;
constexpr uint32_t HOVER_REQUESTED = 3;
constexpr uint32_t TRAJECTORY_TRACKING_REQUESTED = 6;

// 内部条件事件
constexpr uint32_t ALTITUDE_REACHED = 10;
constexpr uint32_t POSITION_REACHED = 11;
constexpr uint32_t TIMEOUT = 12;
constexpr uint32_t TOUCHDOWN = 13;        // 触地（降落完成）
constexpr uint32_t TAKEOFF_TIMEOUT = 15;  // 起飞超时
constexpr uint32_t ALTCTL_READY = 16;  // 定高模式就绪（接收到足够的ALTCTL状态帧）
constexpr uint32_t OFFBOARD_READY = 17;  // OFFBOARD模式就绪（接收到足够的OFFBOARD状态帧）
constexpr uint32_t ARM_READY = 18;       // ARM解锁就绪（接收到足够的ARM状态帧）
constexpr uint32_t REFERENCE_TRAJECTORY_FINISHED = 19;  // 跟踪参考正常结束，保护性退回悬停

// 运行时安全检查事件（ID 20-49）- 边沿触发，仅在状态变化时发布
// 传感器超时
constexpr uint32_t SAFE_TIMEOUT_LOCAL_POS = 20;
constexpr uint32_t SAFE_TIMEOUT_LOCAL_VELOCITY = 21;
constexpr uint32_t SAFE_TIMEOUT_IMU = 22;
constexpr uint32_t SAFE_TIMEOUT_STATE = 23;
constexpr uint32_t SAFE_TIMEOUT_UAV_STATE_ESTIMATE = 27;
constexpr uint32_t SAFE_UAV_STATE_ESTIMATE_UNUSABLE = 28;

// 通信质量 - dt（帧间隔）
constexpr uint32_t SAFE_DEGRADED_DT_LOCAL_POS = 30;
constexpr uint32_t SAFE_DEGRADED_DT_LOCAL_VELOCITY = 31;
constexpr uint32_t SAFE_DEGRADED_DT_IMU = 32;
constexpr uint32_t SAFE_DEGRADED_DT_STATE = 33;

// 通信质量 - jitter（抖动）
constexpr uint32_t SAFE_DEGRADED_JITTER_LOCAL_POS = 34;
constexpr uint32_t SAFE_DEGRADED_JITTER_LOCAL_VELOCITY = 35;
constexpr uint32_t SAFE_DEGRADED_JITTER_IMU = 36;
constexpr uint32_t SAFE_DEGRADED_JITTER_STATE = 37;

// 地理围栏和速度
constexpr uint32_t SAFE_GEOFENCE_VIOLATION = 40;
constexpr uint32_t SAFE_VELOCITY_XY_EXCEEDED = 41;
constexpr uint32_t SAFE_VELOCITY_Z_EXCEEDED = 42;

// 控制饱和和电池
constexpr uint32_t SAFE_CONTROL_SATURATION_XY = 43;
constexpr uint32_t SAFE_CONTROL_SATURATION_Z = 44;
constexpr uint32_t SAFE_LOW_BATTERY = 45;
constexpr uint32_t SAFE_CRITICAL_BATTERY = 46;

// 位置跳变检测
constexpr uint32_t SAFE_POSITION_JUMP = 47;  // 本地位置跳变

// VRPN 质量事件
constexpr uint32_t SAFE_VRPN_EFFECTIVE_FREQ_LOW = 48;  // VRPN有效频率过低
constexpr uint32_t SAFE_VRPN_POSITION_JUMP = 49;       // VRPN位姿跳变
constexpr uint32_t SAFE_TIMEOUT_VRPN_POSE = 50;        // VRPN/Vision位姿超时
constexpr uint32_t SAFE_VRPN_POSE_INVALID = 51;        // VRPN/Vision位姿无效(NaN/Inf/四元数)
constexpr uint32_t SAFE_LOCAL_POSE_INVALID = 52;       // 本地位姿无效(NaN/Inf/四元数)
constexpr uint32_t SAFE_MOCAP_GROSS_BOUNDS_VIOLATION = 53;  // 动捕粗边界越界
constexpr uint32_t SAFE_ALIGNED_POSE_ERROR_EXCEEDED = 54;   // 时间对齐本地-动捕位置偏差超限
constexpr uint32_t SAFE_LOCAL_GROSS_BOUNDS_VIOLATION = 55;  // 本地位姿粗边界越界
}  // namespace event_type

namespace output_event_type {
constexpr uint32_t REQUEST_ARMING = 10000;
constexpr uint32_t REQUEST_MODE = 10002;
constexpr uint32_t PUBLISH_SETPOINT = 10004;
constexpr uint32_t PUBLISH_ATTITUDE_RATE_TARGET = 10005;
constexpr uint32_t REQUEST_NMPC_SOLVE = 10006;
constexpr uint32_t PUBLISH_CONTROLLER_STATUS = 10007;
constexpr uint32_t PUBLISH_SENSOR_STATS = 10008;
constexpr uint32_t PUBLISH_STATE_MACHINE_EVENTS = 10009;
constexpr uint32_t PRINT_SENSOR_DEBUG = 10010;
constexpr uint32_t PUBLISH_TRACKING_ERROR = 10012;
constexpr uint32_t PUBLISH_REFERENCE_TRAJECTORY_ACTIVATION = 10013;
}  // namespace output_event_type

// 转移优先级常量
namespace transition_priority {
// 紧急事件：最高优先级，安全相关
constexpr int EMERGENCY = 100;  // 紧急停止、严重故障
constexpr int CRITICAL = 90;    // 传感器失效、电池低等

// 用户命令：高优先级，响应用户操作
constexpr int USER_COMMAND = 80;  // 降落命令等关键操作
constexpr int COMMAND = 50;       // 一般用户命令

// 自动条件：低优先级，自动化转移
constexpr int AUTOMATIC = 20;  // 高度到达、位置到达
constexpr int DEFAULT = 0;     // 默认优先级
}  // namespace transition_priority

// ============ 数据结构 ============

// 传感器数据（聚合）
// 包含所有传感器测量值，字段名与 ROS 消息保持一致
struct SensorData {
    // Derived from ControllerConfig at setConfig, not a second configuration owner.
    FeedbackSource feedback_source{FeedbackSource::RIGID_ESTIMATE};
    Eigen::Vector3d mavros_body_rate{Eigen::Vector3d::Zero()};
    Eigen::Vector3d mavros_world_acceleration{Eigen::Vector3d::Zero()};
    double mavros_imu_stamp{0.0};
    bool requires_calibrated_imu{false};
    std::optional<double> calibrated_imu_rx_s, calibrated_imu_monotonic_s;
    bool mavros_inertial_valid{false};
    // DFBC/NMPC feedback from rigid_state_estimator_msgs/RigidStateEstimate.
    // PX4_LOCAL and SMC do not track these fields.
    double x{0.0}, y{0.0}, z{0.0};

    // Estimator velocity (m/s). DFBC/NMPC only.
    double vx{0.0}, vy{0.0}, vz{0.0};

    // 姿态四元数 - 来自 geometry_msgs/PoseStamped 或 sensor_msgs/Imu
    // 使用四元数避免欧拉角奇异点
    double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};

    // 角速度 (rad/s)
    double wx{0.0}, wy{0.0}, wz{0.0};

    // 世界系线加速度 (m/s^2)、重力向量和体轴加速度 bias
    // 来自 rigid_state_estimator_msgs/RigidStateEstimate
    double ax{0.0}, ay{0.0}, az{0.0};
    double gx{0.0}, gy{0.0}, gz{-9.8066};
    double accel_bias_x{0.0}, accel_bias_y{0.0}, accel_bias_z{0.0};

    uint8_t uav_state_estimator_state{0};
    uint32_t uav_state_estimator_flags{0};
    double uav_state_estimate_stamp{0.0};
    double uav_state_filter_inertial_stamp{0.0};
    double uav_state_filter_pose_stamp{0.0};
    double uav_state_last_vrpn_pose_stamp{0.0};

    // 悬停推力估计 - 来自 hover_thrust_estimator_msgs/hover_thrust/estimate_state
    double hover_thrust_estimate{0.0};
    double hover_thrust_estimate_stamp{0.0};
    bool hover_thrust_estimate_available{false};
    uint32_t hover_thrust_estimate_flags{0};

    // 电池数据 - 来自 sensor_msgs/BatteryState
    double battery_percentage{0.0};  // 电量百分比 (0.0-1.0)

    // ========== 飞控状态（来自 mavros_msgs/State）==========
    bool fcu_connected{false};     // 飞控连接状态
    bool fcu_armed{false};         // 电机解锁状态
    bool fcu_guided{false};        // 引导模式
    bool fcu_manual_input{false};  // 遥控器输入状态（检测RC接管）
    std::string fcu_mode{""};      // 当前飞行模式（如 "OFFBOARD"）
    uint8_t fcu_system_status{0};  // 系统状态码（MAV_STATE 原始值）

    // 话题统计数据
    // Per-topic receive statistics. The core reads is_active/is_new; the ROS
    // edge fills the whole struct (sensor_input_producer.cpp, syncStats).
    struct TopicStats {
        double frequency_hz{-1.0};
        double dt_max{0.0};
        double time_since_last_msg{0.0};
        double jitter{0.0};
        Time last_message_time;
        Time last_liveness_time;  // Steady receipt on a physical host, domain receipt in simulation.
        bool is_active{false};
        bool is_new{false};
    };
    TopicStats uav_state_estimate_stats, local_pos_stats, local_velocity_stats, imu_stats,
        state_stats, battery_stats;

    // MAVROS local_position pose and velocity_local. PX4_LOCAL and SMC track
    // these. Health also compares them with the canonical pose below.
    double local_x{0.0}, local_y{0.0}, local_z{0.0};
    double local_qx{0.0}, local_qy{0.0}, local_qz{0.0}, local_qw{1.0};
    double local_vx{0.0}, local_vy{0.0}, local_vz{0.0};

    // Only a complete source pair enters this value. The independent fields
    // above retain their original statistics, hover and legacy-mode duties.
    struct LocalPv {
        Eigen::Vector3d position;
        Eigen::Vector3d velocity;
        double rx_s{0.0};
        uint64_t pair_stamp_ns{0};
        uint64_t clock_generation{0};
        double pair_receipt_monotonic_s{0.0};
    };
    std::optional<LocalPv> paired_local_pv;
    uint64_t local_pv_generation{0};
    uint64_t local_pose_epoch{0};
    static constexpr size_t kAcceptedPoseStampCapacity = 32;
    std::array<uint64_t, kAcceptedPoseStampCapacity> accepted_local_pose_stamps_ns{};
    size_t accepted_local_pose_stamp_head{0};
    size_t accepted_local_pose_stamp_count{0};
    bool paired_local_pv_awaiting_fresh_pose{false};
    bool fcu_disconnected_for_pv{false};
    std::optional<uint64_t> last_paired_local_pv_stamp_ns;
    std::optional<uint64_t> min_paired_local_pv_stamp_ns;
    double current_monotonic_s{0.0};
    std::optional<Time> current_monotonic_time;
    std::optional<double> last_fcu_connected_rx_s;
    std::optional<double> last_fcu_connected_rx_monotonic_s;
    uint64_t fcu_disconnect_count{0};

    // Canonical pose used by the aligned pairing & mocap anomaly checks. Not SMC feedback.
    double vrpn_x{0.0}, vrpn_y{0.0}, vrpn_z{0.0};
    double vrpn_qx{0.0}, vrpn_qy{0.0}, vrpn_qz{0.0}, vrpn_qw{1.0};
    TopicStats vrpn_pose_stats;

    bool local_pose_invalid{false};
    bool vrpn_pose_invalid{false};
    uint64_t local_pose_invalid_count{0};
    uint64_t vrpn_pose_invalid_count{0};
    // Raw chronological samples and trusted spatial samples have different watermarks.
    std::optional<uint64_t> vrpn_raw_stamp_ns;
    std::optional<double> vrpn_raw_rx_s;
    bool vrpn_pending_clock_reset{false};
    struct MocapRejection {
        enum class Kind { Invalid, PositionJump, AttitudeJump };
        Kind kind{Kind::Invalid};
        unsigned count{0};
        double first_rx_s{0.0}, last_rx_s{0.0};
        double measured{0.0}, limit{0.0};
        double x{0.0}, y{0.0}, z{0.0};
    } mocap_rejection;
    uint64_t local_clock_reset_count{0};
    uint64_t vrpn_clock_reset_count{0};
    uint64_t local_stamp_anomaly_count{0};
    uint64_t vrpn_stamp_anomaly_count{0};
    std::optional<double> last_valid_local_rx_s;
    std::optional<double> last_valid_vrpn_rx_s;
    std::optional<double> last_valid_local_rx_monotonic_s;
    std::optional<double> last_valid_vrpn_rx_monotonic_s;
    std::optional<uint64_t> last_valid_local_stamp_ns;
    std::optional<uint64_t> last_valid_vrpn_stamp_ns;
    struct PoseEpochCandidate {
        static constexpr size_t kMinFrames = 3;
        static constexpr size_t kRecentStampCapacity = 128;
        std::array<uint64_t, kRecentStampCapacity> recent_stamps{};
        size_t recent_head{0};
        size_t recent_count{0};
        uint64_t epoch_first_ns{0}, retired_first_ns{0}, retired_last_ns{0};
        double reset_started_s{-1.0}, reset_confirmed_s{-1.0};
        std::array<uint64_t, kMinFrames> stamp_ns{};
        std::array<double, kMinFrames> rx_s{};
        size_t count{0};
        bool forward_jump{false};
    };
    PoseEpochCandidate local_epoch_candidate;
    PoseEpochCandidate vrpn_epoch_candidate;
    PoseEpochCandidate imu_epoch_candidate;
    std::optional<uint64_t> calibrated_imu_stamp_ns;

    struct PoseSample {
        uint64_t seq{0};
        uint64_t stamp_ns{0};
        double stamp_s{0.0};
        double rx_s{0.0};
        double monotonic_rx_s{0.0};
        bool received_monotonic{false};
        bool has_header_stamp{false};
        bool clock_reset{false};
        double x{0.0}, y{0.0}, z{0.0};
        double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};
    };
    struct PoseRing {
        static constexpr size_t kCapacity = 64;
        std::array<PoseSample, kCapacity> samples{};
        size_t head{0};
        size_t count{0};
    };
    std::optional<PoseSample> optical_reacquisition;
    uint64_t local_pose_seq{0};
    uint64_t vrpn_pose_seq{0};
    PoseRing local_pose_ring;
    PoseRing vrpn_pose_ring;

    SensorData() = default;
};

// 目标设定点
// 字段名与 mavros_msgs/PositionTarget 保持一致
struct Setpoint {
    // 位置目标 (m) - 对应 position.{x,y,z}
    double x{0.0}, y{0.0}, z{0.0};

    // 速度目标 (m/s) - 对应 velocity.{x,y,z}
    double vx{0.0}, vy{0.0}, vz{0.0};

    // 加速度目标 (m/s^2) - 对应 acceleration_or_force.{x,y,z}
    double ax{0.0}, ay{0.0}, az{0.0};

    // 姿态目标（四元数）- 对应 orientation.{x,y,z,w}
    // 注意：MAVROS PositionTarget 不支持四元数姿态，仅支持 yaw
    // 这里保留四元数用于内部计算，发布时转换为 yaw
    double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};

    // 偏航角速度目标 (rad/s) - 对应 yaw_rate
    double yaw_rate{0.0};

    // 类型掩码：控制哪些字段被忽略
    // 位定义（与 MAVROS PositionTarget.type_mask 完全兼容）:
    //   bit 0 (1):    IGNORE_PX       - 忽略 x
    //   bit 1 (2):    IGNORE_PY       - 忽略 y
    //   bit 2 (4):    IGNORE_PZ       - 忽略 z
    //   bit 3 (8):    IGNORE_VX       - 忽略 vx
    //   bit 4 (16):   IGNORE_VY       - 忽略 vy
    //   bit 5 (32):   IGNORE_VZ       - 忽略 vz
    //   bit 6 (64):   IGNORE_AFX      - 忽略 ax
    //   bit 7 (128):  IGNORE_AFY      - 忽略 ay
    //   bit 8 (256):  IGNORE_AFZ      - 忽略 az
    //   bit 9 (512):  FORCE           - acceleration_or_force 是力，不是加速度
    //   bit 10 (1024): IGNORE_YAW     - 忽略 yaw
    //   bit 11 (2048): IGNORE_YAW_RATE - 忽略 yaw_rate
    //
    // 示例：
    //   位置控制: type_mask = 0b111111111000 = 3576
    //             (忽略速度、加速度、偏航角速度，仅使用位置和偏航)
    //   速度控制: type_mask = 0b111111000111 = 4039
    //             (忽略位置、加速度、偏航角速度，仅使用速度和偏航)
    //   加速度+偏航控制: type_mask = 0b100000111111 = 2111
    //             (忽略位置、速度、偏航角速度，仅使用加速度和偏航)
    uint16_t type_mask{0};

    // 坐标系：对应 coordinate_frame
    // mavros_msgs::PositionTarget 定义的坐标系常量：
    //   FRAME_LOCAL_NED = 1   - 本地北-东-地坐标系（实际是ENU，MAVROS会转换）
    //   FRAME_LOCAL_OFFSET_NED = 7 - 相对于当前位置的偏移
    //   FRAME_BODY_NED = 8    - 机体坐标系
    //   FRAME_BODY_OFFSET_NED = 9 - 相对于当前机体的偏移
    // 默认值：FRAME_LOCAL_NED (1)
    uint8_t coordinate_frame{1};

    Setpoint() = default;
};

// UAV NMPC 输出：body-rate + normalized thrust -> mavros/setpoint_raw/attitude
struct AttitudeRateTarget {
    double body_rate_x{0.0};
    double body_rate_y{0.0};
    double body_rate_z{0.0};
    double thrust{0.0};

    AttitudeRateTarget() = default;
};

// MPC轨迹状态（用于连续轨迹生成）
// 基于状态空间模型：h_i(t) = e^{A*Δt} * E * δ_i(k) + ∫ e^{A*(t-s)} * B * τ_i(k)
// ds
struct MpcTrajectoryState {
    // 离散规划结果（来自 MPC 规划周期）
    Eigen::Vector3d position_k;      // δ_p(k)：离散位置偏移
    Eigen::Vector3d velocity_k;      // δ_v(k)：离散速度偏移
    Eigen::Vector3d acceleration_k;  // τ_i(k)：控制输入（加速度）

    // 时间戳
    Time planning_time;  // k*ε：MPC规划时刻
    // Physical ROS only: header activation is still in ROS time. Once active,
    // the stage runs on this fixed steady-clock epoch.
    std::optional<double> steady_stage_start_s;
    bool anchor_steady_on_activation{false};
    double receipt_wall_minus_steady_s{0.0};
    double scheduled_lead_s{0.0};

    // 姿态和控制字段
    double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};  // 四元数
    double yaw_rate{0.0};                       // 偏航角速度
    uint16_t type_mask{0};                      // 控制掩码
    uint8_t coordinate_frame{1};                // 坐标系

    // 状态标志
    bool is_valid{false};           // 数据是否有效
    bool new_data_received{false};  // 保留字段：MPC帧切换由 active/pending 缓存控制

    MpcTrajectoryState()
        : position_k(Eigen::Vector3d::Zero()),
          velocity_k(Eigen::Vector3d::Zero()),
          acceleration_k(Eigen::Vector3d::Zero()) {}
};

}  // namespace px4_multirotor_controller
