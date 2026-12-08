#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <communication/vision/ab_protocol.hpp>
#include <control/angle.h>
#include <control/feedforward.h>
#include <control/motor_position.h>
#include <control/motor_velocity.h>
#include <control/slew_rate_limiter.h>
#include <core/attitude.hpp>
#include <robotics/chassis/reference_v4_motion.hpp>
#include <robotics/chassis/spin_speed_profile.hpp>
#include <robotics/execution/big_yaw_heading_follower.hpp>
#include <robotics/gimbal/dual_yaw_motion_allocator.hpp>
#if SKYWALKER_HAS_HEAD_IMU_VISION
#include <robotics/gimbal/head_imu_vision_controller.hpp>
#else
#include <robotics/gimbal/inertial_gimbal.hpp>
#endif
#include <robotics/swerve/swerve_chassis.hpp>
#include <robotics/vehicle/big_yaw_profile.hpp>
#include <robotics/vehicle/calibration.hpp>
#include <robotics/vehicle/gimbal_profile.hpp>
#include <robotics/vehicle/manual_profile.hpp>
#include <robotics/vehicle/swerve_profile.hpp>

namespace py = pybind11;

namespace {
using namespace skywalker;
using namespace skywalker::robotics;
namespace veh = skywalker::robotics::vehicle;

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;

enum class SimControlMode : int {
    VisionMpc = 0,
    FixedTarget = 1,
    CruiseScan = 2,
};

struct SensorInput {
    double sim_time_s = 0.0;

    std::array<float, 4> chassis_steer_pos{0, 0, 0, 0};
    std::array<float, 4> chassis_steer_vel{0, 0, 0, 0};
    std::array<float, 4> chassis_drive_vel{0, 0, 0, 0};

    float chassis_gyro_z = 0.0f;
    float carrier_gyro_z = 0.0f;
    float carrier_yaw_rad = 0.0f;

    float big_yaw_pos_rad = 0.0f;
    float big_yaw_vel_rad_s = 0.0f;

    // MuJoCo joint positions relative to rest pose (small_yaw q=0 -> yaw_center_rad; pitch q=0 -> horizontal)
    float small_yaw_pos_rad = 0.0f;
    float small_yaw_vel_rad_s = 0.0f;
    float pitch_pos_rad = 0.0f;
    float pitch_vel_rad_s = 0.0f;

    // Head CAN3 IMU (w, x, y, z) and body-frame gyro (rad/s)
    std::array<float, 4> head_quat{1.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 3> head_gyro{0.0f, 0.0f, 0.0f};

    // Gimbal-frame chassis translation command (m/s)
    float chassis_vx_cmd = 0.0f;
    float chassis_vy_cmd = 0.0f;

    // Runtime interactive toggles
    bool spin_enabled = false;
    bool feedforward_enabled = true;
    bool soft_limits_enabled = true;
    int mode = static_cast<int>(SimControlMode::FixedTarget);

    // Fixed target in world coordinates (rad)
    float fixed_yaw_target_rad = 0.0f;
    float fixed_pitch_target_rad = 0.0f;
};

struct ControlOutput {
    std::array<float, 4> steer_current_a{0, 0, 0, 0};
    std::array<float, 4> drive_current_a{0, 0, 0, 0};
    float big_yaw_torque_nm = 0.0f;
    float small_yaw_current_a = 0.0f;
    float pitch_torque_nm = 0.0f;

    // Telemetry / diagnostics
    float spin_target_rad_s = 0.0f;
    float spin_applied_rad_s = 0.0f;
    float head_yaw_rad = 0.0f;
    float head_pitch_rad = 0.0f;
    float head_yaw_rate_rad_s = 0.0f;
    float head_pitch_rate_rad_s = 0.0f;

    float yaw_world_ref_rad = 0.0f;
    float yaw_world_rate_rad_s = 0.0f;
    float pitch_world_ref_rad = 0.0f;
    float pitch_world_rate_rad_s = 0.0f;
    float target_yaw_raw_rad = 0.0f;
    float target_pitch_raw_rad = 0.0f;

    float big_yaw_world_intent_rad_s = 0.0f;
    float big_yaw_joint_rate_cmd_rad_s = 0.0f;

    float small_yaw_enc_rad = 0.0f;
    float pitch_enc_rad = 0.0f;

    bool travel_limited = false;
    bool tracking_limited = false;
    bool vision_active = false;
    bool fire_requested = false;

    std::uint32_t ab_rx_frames = 0;
    std::uint32_t ab_crc_errors = 0;
    std::uint32_t ab_invalid_frames = 0;
};

class LocalCommandSink final : public communication::vision::CommandSink {
public:
    int accept(const communication::vision::AimCommand &cmd, core::TimeUs rx_time_us) override {
        latest = cmd;
        last_rx_us = rx_time_us;
        has_cmd = true;
        return 0;
    }
    void reset() {
        latest = {};
        last_rx_us = 0;
        has_cmd = false;
    }
    communication::vision::AimCommand latest{};
    core::TimeUs last_rx_us = 0;
    bool has_cmd = false;
};

static core::TimeUs toTimeUs(double sim_time_s) {
    if (!(sim_time_s > 0.0))
        return 1000ULL;
    return static_cast<core::TimeUs>(sim_time_s * 1e6) + 1000ULL;
}

class SkywalkerController {
public:
    SkywalkerController()
        : ab_protocol_({.command_reference = veh::head_reference, .allow_unknown_ballistics = true}),
          spin_(veh::spinProfileConfig()),
          swerve_(veh::swerveConfig()),
          dual_yaw_limited_(veh::dualYawAllocatorConfig()),
          dual_yaw_unlimited_(makeUnlimitedDualYawConfig()),
          heading_follower_(veh::bigYawHeadingFollowerConfig()),
#if SKYWALKER_HAS_HEAD_IMU_VISION
          vision_ctrl_limited_(veh::sentryVisionImuConfig()),
          vision_ctrl_unlimited_(makeUnlimitedVisionConfig(true)),
          vision_ctrl_limited_noff_(makeNoFfVisionConfig(false)),
          vision_ctrl_unlimited_noff_(makeNoFfVisionConfig(true)),
#else
          inertial_limited_(veh::sentryInertialConfig()),
          inertial_unlimited_(makeUnlimitedInertialConfig()),
#endif
          yaw_motor_cfg_(veh::yawMotorConfig()),
          pitch_motor_cfg_(veh::pitchMotorConfig()) {
        init();
    }

    void init() {
        ab_protocol_.reset();
        vision_sink_.reset();
        spin_.reset();
        dual_yaw_limited_.reset();
        dual_yaw_unlimited_.reset();
        heading_follower_.reset();

        swerve_initialized_ = false;
        small_yaw_ext_init_ = false;
        pitch_ext_init_ = false;
        small_yaw_pos_init_ = false;
        pitch_pos_init_ = false;
        vision_pos_seeded_ = false;
        big_yaw_init_ = false;
        cruise_initialized_ = false;
        prev_mode_ = -1;
        prev_limits_ = true;
        seq_ = 1;
#if !SKYWALKER_HAS_HEAD_IMU_VISION
        (void)inertial_limited_.suspend(1000ULL, WaitReason::Command);
        (void)inertial_unlimited_.suspend(1000ULL, WaitReason::Command);
#endif

        control_slew_rate_reset(&big_yaw_slew_, 0.0f);
        control_pid_reset(&big_yaw_pid_state_, 0.0f);
    }

    int feed_vision_rx(const py::bytes &data, double sim_time_s) {
        std::string buf = data;
        if (buf.empty())
            return 0;
        const core::TimeUs rx_us = toTimeUs(sim_time_s);
        return ab_protocol_.consume(reinterpret_cast<const std::uint8_t *>(buf.data()), buf.size(), rx_us,
                                    vision_sink_);
    }

    py::bytes encode_vision_tx(double sim_time_s, const std::array<float, 4> &head_quat_wxyz,
                               const std::array<float, 3> &head_gyro_xyz, int mode_int, float bullet_speed_m_s,
                               std::uint16_t bullet_count) {
        const core::TimeUs now_us = toTimeUs(sim_time_s);
        communication::vision::Feedback fb{};
        fb.mode = static_cast<communication::vision::Mode>(std::clamp(mode_int, 0, 3));
        fb.reference = veh::head_reference;
        fb.orientation.value = {head_quat_wxyz[0], head_quat_wxyz[1], head_quat_wxyz[2], head_quat_wxyz[3]};
        fb.orientation.stamp = {now_us, seq_, true};
        fb.gyro_rad_s.value = {head_gyro_xyz[0], head_gyro_xyz[1], head_gyro_xyz[2]};
        fb.gyro_rad_s.stamp = {now_us, seq_, true};
        if (std::isfinite(bullet_speed_m_s) && bullet_speed_m_s > 0.0f) {
            fb.bullet_speed_m_s = {bullet_speed_m_s, {now_us, seq_, true}};
            fb.bullet_count = {bullet_count, {now_us, seq_, true}};
        }

        std::uint8_t frame[communication::vision::AbProtocol::FeedbackSize]{};
        const int n = ab_protocol_.encodeFeedback(fb, now_us, frame, sizeof(frame));
        if (n <= 0)
            return py::bytes();
        return py::bytes(reinterpret_cast<const char *>(frame), static_cast<std::size_t>(n));
    }

    ControlOutput step(const SensorInput &in, float dt_s) {
        ControlOutput out{};
        const float dt = std::clamp(dt_s < 0.001001f && dt_s >= 0.0009f ? 0.001001f : dt_s, 0.001001f, 0.019f);
        const core::TimeUs now_us = toTimeUs(in.sim_time_s);
        const std::uint64_t now_ms = now_us / 1000ULL;
        ++seq_;

        if (in.mode != prev_mode_ || in.soft_limits_enabled != prev_limits_) {
            dual_yaw_limited_.reset();
            dual_yaw_unlimited_.reset();
#if !SKYWALKER_HAS_HEAD_IMU_VISION
            (void)inertial_limited_.suspend(now_us, WaitReason::Command);
            (void)inertial_unlimited_.suspend(now_us, WaitReason::Command);
#endif
            small_yaw_ext_init_ = false;
            pitch_ext_init_ = false;
            small_yaw_pos_init_ = false;
            pitch_pos_init_ = false;
            vision_pos_seeded_ = false;
            cruise_initialized_ = false;
            prev_mode_ = in.mode;
            prev_limits_ = in.soft_limits_enabled;
        }

        // 1. Head IMU Attitude & Euler rates (matching sentry_gimbal/src/main.cpp)
        core::Quaternion q_head{in.head_quat[0], in.head_quat[1], in.head_quat[2], in.head_quat[3]};
        if (!core::normalize(q_head))
            q_head = {1.0f, 0.0f, 0.0f, 0.0f};
        const auto head_euler = core::euler(q_head);
        const float cos_pitch = std::fabs(std::cos(head_euler.pitch)) > 0.05f ? std::cos(head_euler.pitch) : 0.05f;
        const float head_yaw_rate =
            (std::sin(head_euler.roll) * in.head_gyro[1] + std::cos(head_euler.roll) * in.head_gyro[2]) / cos_pitch;
        const float head_pitch_rate =
            std::cos(head_euler.roll) * in.head_gyro[1] - std::sin(head_euler.roll) * in.head_gyro[2];

        out.head_yaw_rad = head_euler.yaw;
        out.head_pitch_rad = head_euler.pitch;
        out.head_yaw_rate_rad_s = head_yaw_rate;
        out.head_pitch_rate_rad_s = head_pitch_rate;

        // 2. Joint encoder coordinate transforms matching calibration.hpp
        // small_yaw: q=0 -> yaw_center_rad (0.35), direction = +1
        const float small_yaw_enc = veh::yaw_center_rad + veh::small_yaw.direction * in.small_yaw_pos_rad;
        const float small_yaw_enc_vel = veh::small_yaw.direction * in.small_yaw_vel_rad_s;
        // pitch: q=0 -> horizontal (3.00), MuJoCo +Y is nose DOWN, calibration pitch.direction = -1 (nose UP positive)
        const float pitch_enc = veh::vision_pitch_horizontal_rad + veh::pitch.direction * in.pitch_pos_rad;
        const float pitch_enc_vel = veh::pitch.direction * in.pitch_vel_rad_s;
        // big_yaw: native unwrapped encoder = forward_zero + direction * gear_ratio * q_big_yaw
        const double big_yaw_native_enc =
            static_cast<double>(veh::reference_big_yaw_forward_zero_rad) +
            static_cast<double>(veh::reference_big_yaw.direction) *
                static_cast<double>(veh::reference_big_yaw.gear_ratio) * static_cast<double>(in.big_yaw_pos_rad);

        out.small_yaw_enc_rad = small_yaw_enc;
        out.pitch_enc_rad = pitch_enc;

        // 3. Variable-speed top spin & Swerve Chassis
        const auto spin_out = spin_.update(in.spin_enabled, true, 0.0f, now_us);
        out.spin_target_rad_s = spin_out.target_rad_s;
        out.spin_applied_rad_s = spin_out.applied_rad_s;

        ChassisCommand chassis_cmd{};
        chassis_cmd.mode = ChassisMode::BodyVelocity;
        chassis_cmd.source = ControlSource::Autonomous;
        chassis_cmd.vx_m_s = in.chassis_vx_cmd;
        chassis_cmd.vy_m_s = in.chassis_vy_cmd;
        chassis_cmd.wz_rad_s = spin_out.applied_rad_s;
        chassis_cmd.stamp = {now_ms, seq_, true};

        chassis_cmd = referenceV4ChassisToBody(
            chassis_cmd, true, big_yaw_native_enc, veh::reference_big_yaw_forward_zero_rad,
            veh::reference_big_yaw.direction, veh::reference_big_yaw.gear_ratio, veh::chassis_spin_forward_scale,
            veh::chassis_spin_lateral_scale);

        ChassisFeedback chassis_fb{};
        for (std::size_t i = 0; i < 4; ++i) {
            auto &m = chassis_fb.module[i];
            m.steer_absolute_rad = std::remainder(in.chassis_steer_pos[i], kTwoPi);
            m.steer_velocity_rad_s = in.chassis_steer_vel[i];
            m.drive_velocity_rad_s = in.chassis_drive_vel[i];
            m.steer_valid = true;
            m.drive_valid = true;
            m.steer_feedback_stamp_ms = now_ms;
            m.steer_enable_generation = 1;
            m.steer_reference_generation = 1;
            m.drive_enable_generation = 1;
        }
        if (!swerve_initialized_) {
            (void)swerve_.reset(chassis_fb);
            swerve_initialized_ = true;
        }
        ChassisOutput chassis_out{};
        (void)swerve_.step(chassis_cmd, chassis_fb, dt, chassis_out);
        for (std::size_t i = 0; i < 4; ++i) {
            out.steer_current_a[i] = chassis_out.module[i].steer_output_valid ? chassis_out.module[i].steer_effort : 0.0f;
            out.drive_current_a[i] = chassis_out.module[i].drive_output_valid ? chassis_out.module[i].drive_effort : 0.0f;
        }

        // 4. Determine active gimbal mode & target
        const auto sim_mode = static_cast<SimControlMode>(in.mode);
        bool use_vision_pipeline = false;
        float target_yaw_rad = head_euler.yaw;
        float target_yaw_rate = 0.0f;
        float target_yaw_acc = 0.0f;
        float target_pitch_rad = head_euler.pitch;
        float target_pitch_rate = 0.0f;
        float target_pitch_acc = 0.0f;
        float cruise_yaw_rate = 0.0f;
        float cruise_pitch_rate = 0.0f;

        if (sim_mode == SimControlMode::VisionMpc) {
            const bool rx_fresh = vision_sink_.has_cmd && vision_sink_.latest.control_requested &&
                                  now_us >= vision_sink_.last_rx_us && (now_us - vision_sink_.last_rx_us) <= 250000ULL;
            if (rx_fresh) {
                use_vision_pipeline = true;
                out.vision_active = true;
                out.fire_requested = vision_sink_.latest.fire_requested;
                const float local_age_s = static_cast<float>(now_us - vision_sink_.last_rx_us) * 1e-6f;
                const float age_s = in.feedforward_enabled
                                        ? std::min(local_age_s + veh::vision_capture_latency_s, 0.05f)
                                        : 0.0f;
                const auto &yv = vision_sink_.latest.yaw;
                const auto &pv = vision_sink_.latest.pitch;
                const float y_rate_in = in.feedforward_enabled ? yv.rate_rad_s : 0.0f;
                const float y_acc_in = in.feedforward_enabled ? yv.acceleration_rad_s2 : 0.0f;
                const float p_rate_in = in.feedforward_enabled ? pv.rate_rad_s : 0.0f;
                const float p_acc_in = in.feedforward_enabled ? pv.acceleration_rad_s2 : 0.0f;

                target_yaw_rad = std::remainder(yv.angle_rad + y_rate_in * age_s + 0.5f * y_acc_in * age_s * age_s, kTwoPi);
                target_yaw_rate = y_rate_in + y_acc_in * age_s;
                target_yaw_acc = y_acc_in;

                target_pitch_rad = pv.angle_rad + p_rate_in * age_s + 0.5f * p_acc_in * age_s * age_s;
                target_pitch_rate = p_rate_in + p_acc_in * age_s;
                target_pitch_acc = p_acc_in;
            } else {
                // Idle hold at current head orientation (no vision command yet)
                if (!cruise_initialized_) {
                    hold_yaw_rad_ = head_euler.yaw;
                    hold_pitch_rad_ = head_euler.pitch;
                    cruise_initialized_ = true;
                }
                use_vision_pipeline = true;
                target_yaw_rad = hold_yaw_rad_;
                target_pitch_rad = hold_pitch_rad_;
            }
        } else if (sim_mode == SimControlMode::FixedTarget) {
            use_vision_pipeline = true;
            target_yaw_rad = in.fixed_yaw_target_rad;
            target_pitch_rad = in.fixed_pitch_target_rad;
        } else {
            // CruiseScan mode: world yaw rate + oscillating pitch joint rate
            use_vision_pipeline = false;
            if (!cruise_initialized_) {
                cruise_pitch_target_rad_ = pitch_enc;
                cruise_yaw_joint_target_rad_ = small_yaw_enc;
                cruise_pitch_dir_ = 1.0f;
                cruise_initialized_ = true;
            }
            cruise_yaw_rate = veh::cruise_yaw_rate_rad_s;
            const float p_lo = in.soft_limits_enabled ? veh::cruise_pitch_min_rad : (veh::vision_pitch_horizontal_rad - 0.40f);
            const float p_hi = in.soft_limits_enabled ? veh::cruise_pitch_max_rad : (veh::vision_pitch_horizontal_rad + 0.40f);
            if (pitch_enc >= p_hi)
                cruise_pitch_dir_ = -1.0f;
            else if (pitch_enc <= p_lo)
                cruise_pitch_dir_ = 1.0f;
            cruise_pitch_rate = cruise_pitch_dir_ * veh::cruise_pitch_rate_rad_s;
        }

        // 5. Dual-Yaw Motion Allocation
        auto &allocator = in.soft_limits_enabled ? dual_yaw_limited_ : dual_yaw_unlimited_;
        DualYawAllocatorInputs alloc_in{};
        alloc_in.head_rate_target_rad_s = use_vision_pipeline ? 0.0f : cruise_yaw_rate;
        alloc_in.joint_rad = small_yaw_enc;
        alloc_in.joint_rate_rad_s = veh::small_yaw.direction * (head_yaw_rate - in.carrier_gyro_z);
        alloc_in.joint_stamp = {now_us, seq_, true};
        alloc_in.carrier_rate_rad_s = in.feedforward_enabled ? in.carrier_gyro_z : 0.0f;
        alloc_in.carrier_stamp = {now_us, seq_, true};
        alloc_in.carrier_valid = in.feedforward_enabled;
        alloc_in.source_stamp = {now_us, seq_, true};
        alloc_in.head_angle_measured_rad = head_euler.yaw;
        alloc_in.head_angle_valid = true;
        alloc_in.enabled = true;
        alloc_in.permission_valid = true;
        alloc_in.big_yaw_available = true;
        alloc_in.vision_active = use_vision_pipeline;
        alloc_in.vision_angle_rad = target_yaw_rad;
        alloc_in.vision_rate_rad_s = target_yaw_rate;
        alloc_in.vision_acceleration_rad_s2 = target_yaw_acc;
        alloc_in.vision_epoch = 1;

        const auto alloc = allocator.update(alloc_in, now_us);
        out.travel_limited = alloc.travel_limited;
        out.tracking_limited = alloc.tracking_limited;

        const float yaw_world_ref = alloc.head_reference_valid ? alloc.head_angle_rad : target_yaw_rad;
        const float yaw_world_rate = alloc.head_reference_valid ? alloc.head_reference_rate_rad_s : target_yaw_rate;
        out.yaw_world_ref_rad = yaw_world_ref;
        out.yaw_world_rate_rad_s = yaw_world_rate;
        out.pitch_world_ref_rad = target_pitch_rad;
        out.pitch_world_rate_rad_s = target_pitch_rate;
        out.target_yaw_raw_rad = target_yaw_rad;
        out.target_pitch_raw_rad = target_pitch_rad;

        // 6. Small-Yaw & Pitch Control
        if (use_vision_pipeline) {
#if SKYWALKER_HAS_HEAD_IMU_VISION
            const auto &vctrl = selectVisionController(in.soft_limits_enabled, in.feedforward_enabled);
            HeadImuVisionInputs vin{};
            vin.head_yaw_rad = head_euler.yaw;
            vin.head_pitch_rad = head_euler.pitch;
            vin.head_yaw_rate_rad_s = head_yaw_rate;
            vin.head_pitch_rate_rad_s = head_pitch_rate;
            vin.head_valid = true;
            vin.yaw_target_rad = yaw_world_ref;
            vin.yaw_target_rate_rad_s = yaw_world_rate;
            vin.yaw_target_acc_rad_s2 = (alloc.travel_limited || !in.feedforward_enabled) ? 0.0f : target_yaw_acc;
            vin.yaw_target_valid = true;
            vin.pitch_target_rad = target_pitch_rad;
            vin.pitch_target_rate_rad_s = target_pitch_rate;
            vin.pitch_target_acc_rad_s2 = in.feedforward_enabled ? target_pitch_acc : 0.0f;
            vin.pitch_target_valid = true;
            vin.yaw_joint_rad = small_yaw_enc;
            vin.yaw_joint_valid = true;
            vin.pitch_joint_rad = pitch_enc;
            vin.pitch_joint_valid = true;
            vin.carrier_rate_rad_s = in.feedforward_enabled ? in.carrier_gyro_z : 0.0f;
            vin.carrier_valid = in.feedforward_enabled;
            vin.yaw_outward_budget_pos_rad_s = alloc.outward_budget_pos_rad_s;
            vin.yaw_outward_budget_neg_rad_s = alloc.outward_budget_neg_rad_s;
            vin.yaw_budget_valid = alloc.joint_rate_valid && in.soft_limits_enabled;

            const auto vout = vctrl.update(vin);
            if (vout.yaw_valid) {
                out.small_yaw_current_a = veh::small_yaw.direction *
                                          stepExternalVelocity(small_yaw_ext_state_, small_yaw_ext_init_,
                                                               yaw_motor_cfg_.external_velocity, vout.yaw_input, dt);
            }
            if (vout.pitch_valid) {
                const float pitch_effort_motor = stepExternalVelocity(
                    pitch_ext_state_, pitch_ext_init_, pitch_motor_cfg_.external_velocity, vout.pitch_input, dt);
                out.pitch_torque_nm = veh::pitch.direction * pitch_effort_motor;
            }
#else
            // main branch vision pipeline: InertialGimbalAdapter + geometric pitch catch-up
            // feeding the cascaded PositionMotor position/velocity loops.
            auto &ictrl = in.soft_limits_enabled ? inertial_limited_ : inertial_unlimited_;
            InertialGimbalInputs iin{};
            iin.head.state = imu::State::Running;
            iin.head.fresh_mask = imu::Orientation | imu::Gyro;
            iin.head.sample.reference = veh::head_reference;
            iin.head.sample.attitude_quality = imu::AttitudeQuality::Tracking;
            iin.head.sample.orientation = {q_head, {now_us, seq_, true}};
            iin.head.sample.gyro_rad_s = {{in.head_gyro[0], in.head_gyro[1], in.head_gyro[2]}, {now_us, seq_, true}};

            iin.yaw.feedback_fresh = true;
            iin.yaw.position_reference_valid = true;
            iin.yaw.feedback.position_rad = small_yaw_enc;
            iin.yaw.feedback.velocity_rad_s = small_yaw_enc_vel;
            iin.yaw.feedback.valid = motor::FeedbackPosition | motor::FeedbackVelocity;
            iin.yaw.feedback.timestamp_ms = now_ms;

            iin.pitch.feedback_fresh = true;
            iin.pitch.position_reference_valid = true;
            iin.pitch.feedback.position_rad = pitch_enc;
            iin.pitch.feedback.velocity_rad_s = pitch_enc_vel;
            iin.pitch.feedback.valid = motor::FeedbackPosition | motor::FeedbackVelocity;
            iin.pitch.feedback.timestamp_ms = now_ms;

            iin.command.mode = GimbalMode::Rate;
            iin.command.source = ControlSource::Vision;
            iin.command.stamp = {now_ms, seq_, true};
            iin.source_stamp = {now_us, seq_, true};
            iin.prerequisites_ready = true;
            iin.yaw_reference_valid = true;
            iin.yaw_reference_rad = yaw_world_ref;
            iin.yaw_reference_rate_rad_s = in.feedforward_enabled ? yaw_world_rate : 0.0f;

            const auto iout = ictrl.update(iin, now_us);
            if (!vision_pos_seeded_ || alloc.joint_reseed_requested) {
                vision_yaw_joint_target_rad_ = small_yaw_enc;
                vision_pitch_joint_target_rad_ = pitch_enc;
                vision_pos_seeded_ = true;
            }

            float yaw_jrate = iout.yaw_output_valid ? iout.command.yaw_rate_rad_s : 0.0f;
            if (alloc.joint_rate_valid && in.soft_limits_enabled)
                yaw_jrate = std::clamp(yaw_jrate, -alloc.outward_budget_neg_rad_s, alloc.outward_budget_pos_rad_s);
            vision_yaw_joint_target_rad_ += yaw_jrate * dt;
            if (in.soft_limits_enabled)
                vision_yaw_joint_target_rad_ =
                    std::clamp(vision_yaw_joint_target_rad_, veh::yaw_min_rad, veh::yaw_max_rad);

            const auto yaw_pose = core::multiply(
                q_head,
                core::fromEuler({0.0f, -veh::pitch.direction * (pitch_enc - veh::vision_pitch_horizontal_rad), 0.0f}));
            const float cp = std::cos(target_pitch_rad);
            const core::Vec3 world_ray{cp * std::cos(target_yaw_rad), cp * std::sin(target_yaw_rad),
                                       -std::sin(target_pitch_rad)};
            const auto joint_ray = core::rotate(core::conjugate(yaw_pose), world_ray);
            const float p_lo =
                in.soft_limits_enabled ? veh::pitch_min_rad : (veh::vision_pitch_horizontal_rad - 1.2f);
            const float p_hi =
                in.soft_limits_enabled ? veh::pitch_max_rad : (veh::vision_pitch_horizontal_rad + 1.2f);
            const float pitch_geom_target = std::clamp(
                veh::vision_pitch_horizontal_rad +
                    veh::pitch.direction * std::atan2(-joint_ray.z, std::hypot(joint_ray.x, joint_ray.y)),
                p_lo, p_hi);
            const float pitch_jrate = std::clamp((pitch_geom_target - vision_pitch_joint_target_rad_) / dt,
                                                 -veh::manual_max_gimbal_pitch_rate_rad_s,
                                                 veh::manual_max_gimbal_pitch_rate_rad_s);
            vision_pitch_joint_target_rad_ = std::clamp(vision_pitch_joint_target_rad_ + pitch_jrate * dt, p_lo, p_hi);

            auto yaw_pos_cfg = yaw_motor_cfg_.loop;
            if (!in.feedforward_enabled)
                yaw_pos_cfg.velocity_feedforward_gain = 0.0f;
            const float yaw_effort =
                stepPositionLoop(small_yaw_pos_state_, small_yaw_pos_init_, yaw_pos_cfg, vision_yaw_joint_target_rad_,
                                 small_yaw_enc, small_yaw_enc_vel, yaw_jrate, 0.0f, dt);
            out.small_yaw_current_a = veh::small_yaw.direction * yaw_effort;

            auto pitch_pos_cfg = pitch_motor_cfg_.loop;
            if (!in.feedforward_enabled)
                pitch_pos_cfg.velocity_feedforward_gain = 0.0f;
            const float pitch_effort_motor =
                stepPositionLoop(pitch_pos_state_, pitch_pos_init_, pitch_pos_cfg, vision_pitch_joint_target_rad_,
                                 pitch_enc, pitch_enc_vel, pitch_jrate, 0.0f, dt, head_euler.pitch);
            out.pitch_torque_nm = veh::pitch.direction * pitch_effort_motor;
#endif
        } else {
            // CruiseScan cascaded joint position loop
            const float yaw_jrate = alloc.joint_rate_valid
                                        ? alloc.joint_rate_rad_s
                                        : veh::small_yaw.direction * (cruise_yaw_rate - in.carrier_gyro_z);
            cruise_yaw_joint_target_rad_ += yaw_jrate * dt;
            if (in.soft_limits_enabled)
                cruise_yaw_joint_target_rad_ = std::clamp(cruise_yaw_joint_target_rad_, veh::yaw_min_rad, veh::yaw_max_rad);

            cruise_pitch_target_rad_ += cruise_pitch_rate * dt;
            if (in.soft_limits_enabled)
                cruise_pitch_target_rad_ = std::clamp(cruise_pitch_target_rad_, veh::pitch_min_rad, veh::pitch_max_rad);

            const float yaw_effort = stepPositionLoop(small_yaw_pos_state_, small_yaw_pos_init_, yaw_motor_cfg_.loop,
                                                      cruise_yaw_joint_target_rad_, small_yaw_enc, small_yaw_enc_vel,
                                                      yaw_jrate, 0.0f, dt);
            out.small_yaw_current_a = veh::small_yaw.direction * yaw_effort;

            auto pitch_pos_cfg = pitch_motor_cfg_.loop;
#if SKYWALKER_HAS_HEAD_IMU_VISION
            pitch_pos_cfg.velocity.regulator.feedforward = pitch_motor_cfg_.external_velocity.regulator.feedforward;
#endif
            const float pitch_effort_motor =
                stepPositionLoop(pitch_pos_state_, pitch_pos_init_, pitch_pos_cfg, cruise_pitch_target_rad_, pitch_enc,
                                 pitch_enc_vel, cruise_pitch_rate, 0.0f, dt, head_euler.pitch);
            out.pitch_torque_nm = veh::pitch.direction * pitch_effort_motor;
        }

        // 7. Big-Yaw World Heading Follower + Native Velocity Drive Model
        const float big_world_intent = alloc.enabled ? alloc.big.rate_rad_s : 0.0f;
        out.big_yaw_world_intent_rad_s = big_world_intent;

        BigYawWorldHeadingInputs follow_in{};
        follow_in.head.valid = true;
        follow_in.head.yaw_rad = in.carrier_yaw_rad;
        follow_in.head.yaw_rate_rad_s = in.carrier_gyro_z;
        follow_in.head.sender_boot_id = 1;
        follow_in.head.receiver_boot_id = 1;
        follow_in.head.zero_generation = 1;
        follow_in.head.source_age_ms = 0;
        follow_in.head.stamp = {now_ms, seq_, true};
        follow_in.now_ms = now_ms;
        // Axis-coupling feedforward: chassis BMI088 gyro Z
        follow_in.body_rate_rad_s = in.feedforward_enabled ? in.chassis_gyro_z : 0.0f;
        follow_in.desired_world_rate_rad_s = big_world_intent;
        follow_in.dt_s = dt;

        float big_joint_rate_req = 0.0f;
        const int follow_err = heading_follower_.step(follow_in, big_joint_rate_req);
        if (follow_err < 0)
            big_joint_rate_req = 0.0f;

        const float max_big_rate = veh::reference_big_yaw.velocity_limit_rad_s;
        big_joint_rate_req = std::clamp(big_joint_rate_req, -max_big_rate, max_big_rate);

        // Slew limiter matching big_yaw_native_acceleration_rad_s2 (20 rad/s^2)
        const control_slew_rate_config slew_cfg{veh::big_yaw_native_acceleration_rad_s2,
                                                veh::big_yaw_native_acceleration_rad_s2};
        float slewed_big_rate = 0.0f;
        float slewed_big_accel = 0.0f;
        if (control_slew_rate_step(&big_yaw_slew_, &slew_cfg, big_joint_rate_req, dt, &slewed_big_rate,
                                   &slewed_big_accel) < 0) {
            slewed_big_rate = big_joint_rate_req;
        }
        slewed_big_rate = std::clamp(slewed_big_rate, -max_big_rate, max_big_rate);
        out.big_yaw_joint_rate_cmd_rad_s = slewed_big_rate;

        // Simulated DM-J4310 native velocity inner loop
        if (!big_yaw_init_) {
            control_pid_reset(&big_yaw_pid_state_, in.big_yaw_vel_rad_s);
            big_yaw_init_ = true;
        }
        const float big_limit = veh::reference_big_yaw.effort_limit;
        const control_pid_config big_pid_cfg{
            .kp = 4.0f,
            .ki = 15.0f,
            .kd = 0.0f,
            .derivative_tau_s = 0.0f,
            .integral_min = -big_limit * 0.6f,
            .integral_max = big_limit * 0.6f,
            .output_min = -big_limit,
            .output_max = big_limit,
            .deadband = 0.0f,
            .dt_min_s = 0.001f,
            .dt_max_s = 0.020f,
        };
        const control_pid_input big_pid_in{slewed_big_rate, in.big_yaw_vel_rad_s, dt};
        control_pid_result big_pid_res{};
        if (control_pid_step(&big_yaw_pid_state_, &big_pid_cfg, &big_pid_in, &big_pid_res) == 0)
            out.big_yaw_torque_nm = big_pid_res.output;

        const auto stats = ab_protocol_.statistics();
        out.ab_rx_frames = stats.frames;
        out.ab_crc_errors = stats.crc_errors;
        out.ab_invalid_frames = stats.invalid_frames;
        return out;
    }

private:
    static DualYawAllocatorConfig makeUnlimitedDualYawConfig() {
        auto c = veh::dualYawAllocatorConfig();
        c.joint_min_rad = veh::yaw_center_rad - kPi;
        c.joint_max_rad = veh::yaw_center_rad + kPi;
        return c;
    }

#if SKYWALKER_HAS_HEAD_IMU_VISION
    static HeadImuVisionController::Config makeUnlimitedVisionConfig(bool ff) {
        auto c = veh::sentryVisionImuConfig();
        c.yaw_min_rad = veh::yaw_center_rad - kPi;
        c.yaw_max_rad = veh::yaw_center_rad + kPi;
        c.pitch_min_rad = veh::vision_pitch_horizontal_rad - 1.2f;
        c.pitch_max_rad = veh::vision_pitch_horizontal_rad + 1.2f;
        if (!ff) {
            c.yaw_rate_ff_gain = 0.0f;
            c.pitch_rate_ff_gain = 0.0f;
        }
        return c;
    }

    static HeadImuVisionController::Config makeNoFfVisionConfig(bool unlimited) {
        auto c = unlimited ? makeUnlimitedVisionConfig(false) : veh::sentryVisionImuConfig();
        c.yaw_rate_ff_gain = 0.0f;
        c.pitch_rate_ff_gain = 0.0f;
        return c;
    }

    const HeadImuVisionController &selectVisionController(bool limits, bool ff) const {
        if (limits)
            return ff ? vision_ctrl_limited_ : vision_ctrl_limited_noff_;
        return ff ? vision_ctrl_unlimited_ : vision_ctrl_unlimited_noff_;
    }

    static float stepExternalVelocity(control_motor_velocity_state &state, bool &initialized,
                                      const control_motor_velocity_config &cfg,
                                      const control::PositionMotor::ExternalVelocityInput &ext, float dt) {
        const float v_max = cfg.requested_velocity_abs_max_rad_s;
        if (!initialized) {
            const float init_vel = std::clamp(ext.measured_velocity_rad_s, -v_max, v_max);
            control_motor_velocity_reset(&state, ext.measured_velocity_rad_s, init_vel);
            initialized = true;
        }
        const float v_req = std::clamp(ext.velocity_request_rad_s, -v_max, v_max);
        const control_motor_velocity_input vin{v_req, ext.measured_velocity_rad_s, ext.position_reference_rad, dt, false};
        control_motor_velocity_state next = state;
        control_motor_velocity_output vout{};
        if (control_motor_velocity_step(&next, &cfg, &vin, &vout) < 0)
            return 0.0f;
        if (std::fabs(vout.effort_command) > cfg.effort_abs_max) {
            auto retry = vin;
            retry.freeze_integrator = true;
            next = state;
            if (control_motor_velocity_step(&next, &cfg, &retry, &vout) < 0)
                return 0.0f;
        }
        state = next;
        return std::clamp(vout.effort_command, -cfg.effort_abs_max, cfg.effort_abs_max);
    }
#else
    static InertialGimbalAdapter::Config makeUnlimitedInertialConfig() {
        auto c = veh::sentryInertialConfig();
        c.yaw.min_angle_rad = veh::yaw_center_rad - kPi;
        c.yaw.max_angle_rad = veh::yaw_center_rad + kPi;
        c.pitch.min_angle_rad = veh::vision_pitch_horizontal_rad - 1.2f;
        c.pitch.max_angle_rad = veh::vision_pitch_horizontal_rad + 1.2f;
        return c;
    }
#endif

    static float stepPositionLoop(control_motor_position_state &state, bool &initialized,
                                  const control_motor_position_config &cfg, float target_rad, float meas_rad,
                                  float meas_vel_rad_s, float ref_vel, float ref_acc, float dt,
                                  float phys_pos_ref = 0.0f) {
        if (!initialized) {
            control_motor_position_reset(&state, &cfg, meas_rad, meas_vel_rad_s);
            initialized = true;
        }
        const control_motor_position_input pin{
            target_rad, meas_rad, meas_vel_rad_s, dt, phys_pos_ref, true, ref_vel, true, ref_acc, true};
        control_motor_position_state next = state;
        control_motor_position_output pout{};
        if (control_motor_position_step(&next, &cfg, &pin, &pout) < 0)
            return 0.0f;
        state = next;
        return pout.effort_command;
    }

    communication::vision::AbProtocol ab_protocol_;
    LocalCommandSink vision_sink_;
    SpinSpeedProfile spin_;
    SwerveChassis swerve_;
    DualYawMotionAllocator dual_yaw_limited_;
    DualYawMotionAllocator dual_yaw_unlimited_;
    BigYawWorldHeadingFollower heading_follower_;
#if SKYWALKER_HAS_HEAD_IMU_VISION
    HeadImuVisionController vision_ctrl_limited_;
    HeadImuVisionController vision_ctrl_unlimited_;
    HeadImuVisionController vision_ctrl_limited_noff_;
    HeadImuVisionController vision_ctrl_unlimited_noff_;
#else
    InertialGimbalAdapter inertial_limited_;
    InertialGimbalAdapter inertial_unlimited_;
#endif
    control::PositionMotor::Config yaw_motor_cfg_;
    control::PositionMotor::Config pitch_motor_cfg_;

    control_motor_velocity_state small_yaw_ext_state_{};
    control_motor_velocity_state pitch_ext_state_{};
    control_motor_position_state small_yaw_pos_state_{};
    control_motor_position_state pitch_pos_state_{};
    control_slew_rate_state big_yaw_slew_{};
    control_pid_state big_yaw_pid_state_{};

    bool swerve_initialized_ = false;
    bool small_yaw_ext_init_ = false;
    bool pitch_ext_init_ = false;
    bool small_yaw_pos_init_ = false;
    bool pitch_pos_init_ = false;
    bool vision_pos_seeded_ = false;
    bool big_yaw_init_ = false;
    bool cruise_initialized_ = false;

    float hold_yaw_rad_ = 0.0f;
    float hold_pitch_rad_ = 0.0f;
    float vision_yaw_joint_target_rad_ = veh::yaw_center_rad;
    float vision_pitch_joint_target_rad_ = veh::vision_pitch_horizontal_rad;
    float cruise_yaw_joint_target_rad_ = veh::yaw_center_rad;
    float cruise_pitch_target_rad_ = veh::vision_pitch_horizontal_rad;
    float cruise_pitch_dir_ = 1.0f;

    int prev_mode_ = -1;
    bool prev_limits_ = true;
    std::uint32_t seq_ = 1;
};

} // namespace

PYBIND11_MODULE(_skywalker_ctrl, m) {
    m.doc() = "SkyWalker Zephyr C/C++ sentry dual-yaw + swerve control module (compiled from skywalker_code)";
#if SKYWALKER_HAS_HEAD_IMU_VISION
    m.attr("CONTROL_BACKEND") = "dev_head_imu_vision";
#else
    m.attr("CONTROL_BACKEND") = "main_inertial_gimbal";
#endif

    m.attr("MODE_VISION_MPC") = static_cast<int>(SimControlMode::VisionMpc);
    m.attr("MODE_FIXED_TARGET") = static_cast<int>(SimControlMode::FixedTarget);
    m.attr("MODE_CRUISE_SCAN") = static_cast<int>(SimControlMode::CruiseScan);

    m.attr("YAW_CENTER_RAD") = veh::yaw_center_rad;
    m.attr("YAW_MIN_ENC_RAD") = veh::yaw_min_rad;
    m.attr("YAW_MAX_ENC_RAD") = veh::yaw_max_rad;
    m.attr("YAW_MIN_REL_RAD") = veh::yaw_min_rad - veh::yaw_center_rad;
    m.attr("YAW_MAX_REL_RAD") = veh::yaw_max_rad - veh::yaw_center_rad;

    m.attr("PITCH_HORIZ_ENC_RAD") = veh::vision_pitch_horizontal_rad;
    m.attr("PITCH_MIN_REL_RAD") = veh::vision_pitch_horizontal_rad - veh::pitch_max_rad;
    m.attr("PITCH_MAX_REL_RAD") = veh::vision_pitch_horizontal_rad - veh::pitch_min_rad;

    m.attr("WHEEL_RADIUS_M") = veh::wheel_radius_m;
    m.attr("WHEELBASE_M") = veh::wheelbase_m;
    m.attr("TRACK_M") = veh::track_m;
    m.attr("SPIN_RATE_MAX_RAD_S") = veh::spin_rate_max_rad_s;

    m.def("spin_rate_curve_rad_s", &veh::spinRateCurveRadS, py::arg("elapsed_s"));

    py::class_<SensorInput>(m, "SensorInput")
        .def(py::init<>())
        .def_readwrite("sim_time_s", &SensorInput::sim_time_s)
        .def_readwrite("chassis_steer_pos", &SensorInput::chassis_steer_pos)
        .def_readwrite("chassis_steer_vel", &SensorInput::chassis_steer_vel)
        .def_readwrite("chassis_drive_vel", &SensorInput::chassis_drive_vel)
        .def_readwrite("chassis_gyro_z", &SensorInput::chassis_gyro_z)
        .def_readwrite("carrier_gyro_z", &SensorInput::carrier_gyro_z)
        .def_readwrite("carrier_yaw_rad", &SensorInput::carrier_yaw_rad)
        .def_readwrite("big_yaw_pos_rad", &SensorInput::big_yaw_pos_rad)
        .def_readwrite("big_yaw_vel_rad_s", &SensorInput::big_yaw_vel_rad_s)
        .def_readwrite("small_yaw_pos_rad", &SensorInput::small_yaw_pos_rad)
        .def_readwrite("small_yaw_vel_rad_s", &SensorInput::small_yaw_vel_rad_s)
        .def_readwrite("pitch_pos_rad", &SensorInput::pitch_pos_rad)
        .def_readwrite("pitch_vel_rad_s", &SensorInput::pitch_vel_rad_s)
        .def_readwrite("head_quat", &SensorInput::head_quat)
        .def_readwrite("head_gyro", &SensorInput::head_gyro)
        .def_readwrite("chassis_vx_cmd", &SensorInput::chassis_vx_cmd)
        .def_readwrite("chassis_vy_cmd", &SensorInput::chassis_vy_cmd)
        .def_readwrite("spin_enabled", &SensorInput::spin_enabled)
        .def_readwrite("feedforward_enabled", &SensorInput::feedforward_enabled)
        .def_readwrite("soft_limits_enabled", &SensorInput::soft_limits_enabled)
        .def_readwrite("mode", &SensorInput::mode)
        .def_readwrite("fixed_yaw_target_rad", &SensorInput::fixed_yaw_target_rad)
        .def_readwrite("fixed_pitch_target_rad", &SensorInput::fixed_pitch_target_rad);

    py::class_<ControlOutput>(m, "ControlOutput")
        .def(py::init<>())
        .def_readonly("steer_current_a", &ControlOutput::steer_current_a)
        .def_readonly("drive_current_a", &ControlOutput::drive_current_a)
        .def_readonly("big_yaw_torque_nm", &ControlOutput::big_yaw_torque_nm)
        .def_readonly("small_yaw_current_a", &ControlOutput::small_yaw_current_a)
        .def_readonly("pitch_torque_nm", &ControlOutput::pitch_torque_nm)
        .def_readonly("spin_target_rad_s", &ControlOutput::spin_target_rad_s)
        .def_readonly("spin_applied_rad_s", &ControlOutput::spin_applied_rad_s)
        .def_readonly("head_yaw_rad", &ControlOutput::head_yaw_rad)
        .def_readonly("head_pitch_rad", &ControlOutput::head_pitch_rad)
        .def_readonly("head_yaw_rate_rad_s", &ControlOutput::head_yaw_rate_rad_s)
        .def_readonly("head_pitch_rate_rad_s", &ControlOutput::head_pitch_rate_rad_s)
        .def_readonly("yaw_world_ref_rad", &ControlOutput::yaw_world_ref_rad)
        .def_readonly("yaw_world_rate_rad_s", &ControlOutput::yaw_world_rate_rad_s)
        .def_readonly("pitch_world_ref_rad", &ControlOutput::pitch_world_ref_rad)
        .def_readonly("pitch_world_rate_rad_s", &ControlOutput::pitch_world_rate_rad_s)
        .def_readonly("target_yaw_raw_rad", &ControlOutput::target_yaw_raw_rad)
        .def_readonly("target_pitch_raw_rad", &ControlOutput::target_pitch_raw_rad)
        .def_readonly("big_yaw_world_intent_rad_s", &ControlOutput::big_yaw_world_intent_rad_s)
        .def_readonly("big_yaw_joint_rate_cmd_rad_s", &ControlOutput::big_yaw_joint_rate_cmd_rad_s)
        .def_readonly("small_yaw_enc_rad", &ControlOutput::small_yaw_enc_rad)
        .def_readonly("pitch_enc_rad", &ControlOutput::pitch_enc_rad)
        .def_readonly("travel_limited", &ControlOutput::travel_limited)
        .def_readonly("tracking_limited", &ControlOutput::tracking_limited)
        .def_readonly("vision_active", &ControlOutput::vision_active)
        .def_readonly("fire_requested", &ControlOutput::fire_requested)
        .def_readonly("ab_rx_frames", &ControlOutput::ab_rx_frames)
        .def_readonly("ab_crc_errors", &ControlOutput::ab_crc_errors)
        .def_readonly("ab_invalid_frames", &ControlOutput::ab_invalid_frames);

    py::class_<SkywalkerController>(m, "SkywalkerController")
        .def(py::init<>())
        .def("init", &SkywalkerController::init)
        .def("feed_vision_rx", &SkywalkerController::feed_vision_rx, py::arg("data"), py::arg("sim_time_s"))
        .def("encode_vision_tx", &SkywalkerController::encode_vision_tx, py::arg("sim_time_s"),
             py::arg("head_quat_wxyz"), py::arg("head_gyro_xyz"), py::arg("mode") = 1,
             py::arg("bullet_speed_m_s") = 22.0f, py::arg("bullet_count") = 0)
        .def("step", &SkywalkerController::step, py::arg("sensor_in"), py::arg("dt_s"));
}
