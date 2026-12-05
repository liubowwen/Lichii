// SPDX-FileCopyrightText: Copyright 2026 Eden Emulator Project
// SPDX-License-Identifier: GPL-3.0-or-later

// SPDX-License-Identifier: GPL-3.0-or-later

#include "common/common_types.h"
#include "common/logging.h"
#include "core/core_timing.h"
#include "hid_core/frontend/emulated_controller.h"
#include "hid_core/hid_core.h"
#include "hid_core/hid_result.h"
#include "hid_core/hid_util.h"
#include "hid_core/resources/mouse/jcms.h"
#include "hid_core/resources/npad/npad.h"
#include "hid_core/resources/shared_memory_format.h"
#include "hid_core/resources/six_axis/six_axis.h"

namespace Service::HID {

SixAxis::SixAxis(Core::HID::HIDCore& hid_core_, std::shared_ptr<NPad> npad_)
    : ControllerBase{hid_core_}, npad{npad_} {
    for (std::size_t i = 0; i < controller_data.size(); ++i) {
        auto& controller = controller_data[i];
        controller.device = hid_core.GetEmulatedControllerByIndex(i);
    }
}

SixAxis::~SixAxis() = default;

void SixAxis::OnInit() {}
void SixAxis::OnRelease() {}

void SixAxis::OnUpdate(const Core::Timing::CoreTiming& core_timing) {
    std::scoped_lock shared_lock{*shared_mutex};
    ++diagnostic_tick;

    for (std::size_t aruid_index = 0; aruid_index < AruidIndexMax; ++aruid_index) {
        const auto* data = applet_resource->GetAruidDataByIndex(aruid_index);

        if (data == nullptr || !data->flag.is_assigned) {
            continue;
        }

        if (!IsControllerActivated()) {
            return;
        }

        for (std::size_t i = 0; i < controller_data.size(); ++i) {
            NpadSharedMemoryEntry& shared_memory = data->shared_memory_format->npad.npad_entry[i];
            auto& controller = controller_data[i];
            const auto& controller_type = controller.device->GetNpadStyleIndex();

            if (!data->flag.enable_six_axis_sensor) {
                continue;
            }

            if (controller_type == Core::HID::NpadStyleIndex::None ||
                !controller.device->IsConnected()) {
                continue;
            }

            const auto& motion_state = controller.device->GetMotions();

            auto& sixaxis_fullkey_state = controller.sixaxis_fullkey_state;
            auto& sixaxis_handheld_state = controller.sixaxis_handheld_state;
            auto& sixaxis_dual_left_state = controller.sixaxis_dual_left_state;
            auto& sixaxis_dual_right_state = controller.sixaxis_dual_right_state;
            auto& sixaxis_left_lifo_state = controller.sixaxis_left_lifo_state;
            auto& sixaxis_right_lifo_state = controller.sixaxis_right_lifo_state;

            auto& sixaxis_fullkey_lifo = shared_memory.internal_state.sixaxis_fullkey_lifo;
            auto& sixaxis_handheld_lifo = shared_memory.internal_state.sixaxis_handheld_lifo;
            auto& sixaxis_dual_left_lifo = shared_memory.internal_state.sixaxis_dual_left_lifo;
            auto& sixaxis_dual_right_lifo = shared_memory.internal_state.sixaxis_dual_right_lifo;
            auto& sixaxis_left_lifo = shared_memory.internal_state.sixaxis_left_lifo;
            auto& sixaxis_right_lifo = shared_memory.internal_state.sixaxis_right_lifo;

            // Clear previous state
            sixaxis_fullkey_state = {};
            sixaxis_handheld_state = {};
            sixaxis_dual_left_state = {};
            sixaxis_dual_right_state = {};
            sixaxis_left_lifo_state = {};
            sixaxis_right_lifo_state = {};

            const bool motion_enabled = Settings::values.motion_enabled.GetValue();

            controller.sixaxis_at_rest = true;
            if (motion_enabled) {
                for (std::size_t e = 0; e < motion_state.size(); ++e) {
                    if (motion_state[e].accel.elems == std::array<f32, 3>{}) {
                        // No motion source is streaming on this slot. A real IMU never
                        // reports exactly-zero acceleration (gravity is always present),
                        // so treat the slot as at rest instead of invalid zeros.
                        continue;
                    }
                    controller.sixaxis_at_rest =
                        controller.sixaxis_at_rest && motion_state[e].is_at_rest;
                }
            }

            // The 21.0.0+ EnableNpadImu/DisableNpadImu commands are not implemented, and a
            // game may stop a sensor whose restart path we cannot see. Never let a stop
            // request leave a connected pad permanently motionless: always publish the live
            // IMU. Reading a moving sensor a game thinks is stopped is harmless; a dead
            // sensor the game is polling for is the bug this avoids.
            const auto set_motion_state = [&](Core::HID::SixAxisSensorState& state,
                                              const Core::HID::ControllerMotion& hid_state) {
                using namespace std::literals::chrono_literals;
                static constexpr Core::HID::SixAxisSensorState default_motion_state = {
                    .delta_time = std::chrono::nanoseconds(5ms).count(),
                    .accel = {0, 0, -1.0f},
                    .orientation =
                        {
                            Common::Vec<f32, 3>{1.0f, 0, 0},
                            Common::Vec<f32, 3>{0, 1.0f, 0},
                            Common::Vec<f32, 3>{0, 0, 1.0f},
                        },
                    .attribute = {1},
                };
                if (!motion_enabled) {
                    state = default_motion_state;
                    return;
                }
                if (hid_state.accel.elems == std::array<f32, 3>{}) {
                    // No motion input is streaming on this slot (e.g. the joycon driver
                    // failed to enable the IMU). A real IMU never reports exactly-zero
                    // acceleration, so forward a sane at-rest sensor instead of invalid
                    // zeros that break guest sensor self-checks (Switch Sports boot
                    // calibration, and similar motion validation screens).
                    state = default_motion_state;
                    return;
                }
                state.attribute.is_connected.Assign(1);
                state.delta_time = std::chrono::nanoseconds(5ms).count();
                state.accel = hid_state.accel;
                state.gyro = hid_state.gyro;
                state.rotation = hid_state.rotation;
                state.orientation = hid_state.orientation;
            };

            // A standalone Joy-Con only has one IMU, and the game may read any of the style
            // buffers for the npad it lives on: it can retype the pad, an applet can change the
            // style mid-session, or the game can read the "wrong" half of a single Joy-Con. Feed
            // that one physical pad's motion into every buffer of its npad so a style/buffer
            // mismatch can never leave it motionless. Two separate Joy-Cons are separate npads
            // (and separate emulated controllers), so this never mixes two players' hands.
            const bool lone_left = controller.device->IsStandaloneLeftJoycon() &&
                                   !controller.device->IsStandaloneRightJoycon();
            const bool lone_right = controller.device->IsStandaloneRightJoycon() &&
                                    !controller.device->IsStandaloneLeftJoycon();
            const auto pick_motion =
                [&](std::size_t preferred) -> const Core::HID::ControllerMotion& {
                if (motion_state[preferred].accel.elems != std::array<f32, 3>{}) {
                    return motion_state[preferred];
                }
                return motion_state[preferred == 0 ? 1 : 0];
            };

            if (lone_left || lone_right) {
                const auto& source = pick_motion(lone_left ? 0 : 1);
                set_motion_state(sixaxis_fullkey_state, source);
                set_motion_state(sixaxis_handheld_state, source);
                set_motion_state(sixaxis_dual_left_state, source);
                set_motion_state(sixaxis_dual_right_state, source);
                set_motion_state(sixaxis_left_lifo_state, source);
                set_motion_state(sixaxis_right_lifo_state, source);
            } else {
                switch (controller_type) {
                case Core::HID::NpadStyleIndex::None:
                    ASSERT(false);
                    break;
                case Core::HID::NpadStyleIndex::Fullkey: {
                    // A single right Joy-Con streams on slot 1, so reading slot 0 while it runs
                    // as a Pro Controller reports no motion at all. The physical pad wins over
                    // the configured type for the same reason as in the Dual case below.
                    const auto configured_type = controller.device->GetConfiguredNpadStyleIndex();
                    const bool use_right =
                        configured_type == Core::HID::NpadStyleIndex::JoyconRight;
                    set_motion_state(sixaxis_fullkey_state, use_right ? motion_state[1]
                                                                      : motion_state[0]);
                    break;
                }
                case Core::HID::NpadStyleIndex::Handheld:
                    set_motion_state(sixaxis_handheld_state, motion_state[0]);
                    break;
                case Core::HID::NpadStyleIndex::JoyconDual: {
                    // A dual pair runs one emulated controller with both halves bound, so slot 0
                    // is the left Joy-Con and slot 1 is the right one. Keep the earlier fix: a
                    // pad the player actually holds as one hand feeds both dual sensors.
                    const auto configured_type = controller.device->GetConfiguredNpadStyleIndex();
                    if (configured_type == Core::HID::NpadStyleIndex::JoyconLeft) {
                        set_motion_state(sixaxis_dual_left_state, motion_state[0]);
                        set_motion_state(sixaxis_dual_right_state, motion_state[0]);
                    } else if (configured_type == Core::HID::NpadStyleIndex::JoyconRight) {
                        set_motion_state(sixaxis_dual_left_state, motion_state[1]);
                        set_motion_state(sixaxis_dual_right_state, motion_state[1]);
                    } else {
                        set_motion_state(sixaxis_dual_left_state, motion_state[0]);
                        set_motion_state(sixaxis_dual_right_state, motion_state[1]);
                    }
                    if (i == 0) {
                        const u8 placed = hid_core.GetJoycon2SensorsPlaced();
                        if (placed & 1) {
                            ApplyJcmsPlacedPose(sixaxis_dual_left_state, JcmsHand::Left);
                        }
                        if (placed & 2) {
                            ApplyJcmsPlacedPose(sixaxis_dual_right_state, JcmsHand::Right);
                        }
                        if ((placed & ~logged_placed_pose) != 0) {
                            LOG_INFO(Service_HID,
                                     "Six-axis first placed Joy-Con 2 pose: left={}, right={}",
                                     (placed & 1) != 0, (placed & 2) != 0);
                            logged_placed_pose |= placed;
                        }
                    }
                    break;
                }
                case Core::HID::NpadStyleIndex::JoyconLeft:
                    set_motion_state(sixaxis_left_lifo_state, motion_state[0]);
                    break;
                case Core::HID::NpadStyleIndex::JoyconRight:
                    set_motion_state(sixaxis_right_lifo_state, motion_state[1]);
                    break;
                case Core::HID::NpadStyleIndex::Pokeball:
                    using namespace std::literals::chrono_literals;
                    set_motion_state(sixaxis_fullkey_state, motion_state[0]);
                    sixaxis_fullkey_state.delta_time = std::chrono::nanoseconds(15ms).count();
                    break;
                default:
                    break;
                }
            }

            if ((diagnostic_tick % 400) == 0) {
                LOG_INFO(Service_HID,
                         "SixAxis: aruid={:016X} npad_id={} type={} sensor={} at_rest={} "
                         "left_accel=({:.3f},{:.3f},{:.3f}) left_gyro=({:.3f},{:.3f},{:.3f}) "
                         "right_accel=({:.3f},{:.3f},{:.3f}) lone_left={} lone_right={}",
                         data->aruid, IndexToNpadIdType(i),
                         static_cast<int>(controller_type),
                         controller.sixaxis_sensor_enabled, controller.sixaxis_at_rest,
                         sixaxis_left_lifo_state.accel.elems[0],
                         sixaxis_left_lifo_state.accel.elems[1],
                         sixaxis_left_lifo_state.accel.elems[2],
                         sixaxis_left_lifo_state.gyro.elems[0],
                         sixaxis_left_lifo_state.gyro.elems[1],
                         sixaxis_left_lifo_state.gyro.elems[2],
                         sixaxis_right_lifo_state.accel.elems[0],
                         sixaxis_right_lifo_state.accel.elems[1],
                         sixaxis_right_lifo_state.accel.elems[2], lone_left, lone_right);
            }

            sixaxis_fullkey_state.sampling_number =
                sixaxis_fullkey_lifo.lifo.ReadCurrentEntry().state.sampling_number + 1;
            sixaxis_handheld_state.sampling_number =
                sixaxis_handheld_lifo.lifo.ReadCurrentEntry().state.sampling_number + 1;
            sixaxis_dual_left_state.sampling_number =
                sixaxis_dual_left_lifo.lifo.ReadCurrentEntry().state.sampling_number + 1;
            sixaxis_dual_right_state.sampling_number =
                sixaxis_dual_right_lifo.lifo.ReadCurrentEntry().state.sampling_number + 1;
            sixaxis_left_lifo_state.sampling_number =
                sixaxis_left_lifo.lifo.ReadCurrentEntry().state.sampling_number + 1;
            sixaxis_right_lifo_state.sampling_number =
                sixaxis_right_lifo.lifo.ReadCurrentEntry().state.sampling_number + 1;

            if (IndexToNpadIdType(i) == Core::HID::NpadIdType::Handheld) {
                // This buffer only is updated on handheld on HW
                sixaxis_handheld_lifo.lifo.WriteNextEntry(sixaxis_handheld_state);
            } else {
                // Handheld doesn't update this buffer on HW
                sixaxis_fullkey_lifo.lifo.WriteNextEntry(sixaxis_fullkey_state);
            }

            sixaxis_dual_left_lifo.lifo.WriteNextEntry(sixaxis_dual_left_state);
            sixaxis_dual_right_lifo.lifo.WriteNextEntry(sixaxis_dual_right_state);
            sixaxis_left_lifo.lifo.WriteNextEntry(sixaxis_left_lifo_state);
            sixaxis_right_lifo.lifo.WriteNextEntry(sixaxis_right_lifo_state);
        }
    }
}

Result SixAxis::SetGyroscopeZeroDriftMode(const Core::HID::SixAxisSensorHandle& sixaxis_handle,
                                          Core::HID::GyroscopeZeroDriftMode drift_mode) {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    auto& sixaxis = GetSixaxisState(sixaxis_handle);
    auto& controller = GetControllerFromHandle(sixaxis_handle);
    sixaxis.gyroscope_zero_drift_mode = drift_mode;
    controller.device->SetGyroscopeZeroDriftMode(drift_mode);

    return ResultSuccess;
}

Result SixAxis::GetGyroscopeZeroDriftMode(const Core::HID::SixAxisSensorHandle& sixaxis_handle,
                                          Core::HID::GyroscopeZeroDriftMode& drift_mode) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    const auto& sixaxis = GetSixaxisState(sixaxis_handle);
    drift_mode = sixaxis.gyroscope_zero_drift_mode;

    return ResultSuccess;
}

Result SixAxis::IsSixAxisSensorAtRest(const Core::HID::SixAxisSensorHandle& sixaxis_handle,
                                      bool& is_at_rest) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    const auto& controller = GetControllerFromHandle(sixaxis_handle);
    is_at_rest = controller.sixaxis_at_rest;
    return ResultSuccess;
}

Result SixAxis::LoadSixAxisSensorCalibrationParameter(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle,
    Core::HID::SixAxisSensorCalibrationParameter& calibration) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    // TODO: Request this data to the controller. On error return 0xd8ca
    const auto& sixaxis = GetSixaxisState(sixaxis_handle);
    calibration = sixaxis.calibration;
    return ResultSuccess;
}

Result SixAxis::GetSixAxisSensorIcInformation(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle,
    Core::HID::SixAxisSensorIcInformation& ic_information) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    // TODO: Request this data to the controller. On error return 0xd8ca
    const auto& sixaxis = GetSixaxisState(sixaxis_handle);
    ic_information = sixaxis.ic_information;
    return ResultSuccess;
}

Result SixAxis::EnableSixAxisSensorUnalteredPassthrough(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle, bool is_enabled) {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    auto& sixaxis = GetSixaxisState(sixaxis_handle);
    sixaxis.unaltered_passthrough = is_enabled;
    return ResultSuccess;
}

Result SixAxis::IsSixAxisSensorUnalteredPassthroughEnabled(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle, bool& is_enabled) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    const auto& sixaxis = GetSixaxisState(sixaxis_handle);
    is_enabled = sixaxis.unaltered_passthrough;
    return ResultSuccess;
}

Result SixAxis::SetSixAxisEnabled(const Core::HID::SixAxisSensorHandle& sixaxis_handle,
                                  bool sixaxis_status) {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    auto& controller = GetControllerFromHandle(sixaxis_handle);
    controller.sixaxis_sensor_enabled = sixaxis_status;
    return ResultSuccess;
}

Result SixAxis::IsSixAxisSensorFusionEnabled(const Core::HID::SixAxisSensorHandle& sixaxis_handle,
                                             bool& is_fusion_enabled) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    const auto& sixaxis = GetSixaxisState(sixaxis_handle);
    is_fusion_enabled = sixaxis.is_fusion_enabled;

    return ResultSuccess;
}
Result SixAxis::SetSixAxisFusionEnabled(const Core::HID::SixAxisSensorHandle& sixaxis_handle,
                                        bool is_fusion_enabled) {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    auto& sixaxis = GetSixaxisState(sixaxis_handle);
    sixaxis.is_fusion_enabled = is_fusion_enabled;

    return ResultSuccess;
}

Result SixAxis::SetSixAxisFusionParameters(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle,
    Core::HID::SixAxisSensorFusionParameters sixaxis_fusion_parameters) {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    const auto param1 = sixaxis_fusion_parameters.parameter1;
    if (param1 < 0.0f || param1 > 1.0f) {
        return InvalidSixAxisFusionRange;
    }

    auto& sixaxis = GetSixaxisState(sixaxis_handle);
    sixaxis.fusion = sixaxis_fusion_parameters;

    return ResultSuccess;
}

Result SixAxis::GetSixAxisFusionParameters(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle,
    Core::HID::SixAxisSensorFusionParameters& parameters) const {
    const auto is_valid = IsSixaxisHandleValid(sixaxis_handle);
    if (is_valid.IsError()) {
        LOG_ERROR(Service_HID, "Invalid handle, error_code={}", is_valid.raw);
        return is_valid;
    }

    const auto& sixaxis = GetSixaxisState(sixaxis_handle);
    parameters = sixaxis.fusion;

    return ResultSuccess;
}

SixAxis::SixaxisParameters& SixAxis::GetSixaxisState(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle) {
    auto& controller = GetControllerFromHandle(sixaxis_handle);
    switch (sixaxis_handle.npad_type) {
    case Core::HID::NpadStyleIndex::Fullkey:
    case Core::HID::NpadStyleIndex::Pokeball:
        return controller.sixaxis_fullkey;
    case Core::HID::NpadStyleIndex::Handheld:
        return controller.sixaxis_handheld;
    case Core::HID::NpadStyleIndex::JoyconDual:
        if (sixaxis_handle.device_index == Core::HID::DeviceIndex::Left) {
            return controller.sixaxis_dual_left;
        }
        return controller.sixaxis_dual_right;
    case Core::HID::NpadStyleIndex::JoyconLeft:
        return controller.sixaxis_left;
    case Core::HID::NpadStyleIndex::JoyconRight:
        return controller.sixaxis_right;
    default:
        return controller.sixaxis_unknown;
    }
}

const SixAxis::SixaxisParameters& SixAxis::GetSixaxisState(
    const Core::HID::SixAxisSensorHandle& sixaxis_handle) const {
    const auto& controller = GetControllerFromHandle(sixaxis_handle);
    switch (sixaxis_handle.npad_type) {
    case Core::HID::NpadStyleIndex::Fullkey:
    case Core::HID::NpadStyleIndex::Pokeball:
        return controller.sixaxis_fullkey;
    case Core::HID::NpadStyleIndex::Handheld:
        return controller.sixaxis_handheld;
    case Core::HID::NpadStyleIndex::JoyconDual:
        if (sixaxis_handle.device_index == Core::HID::DeviceIndex::Left) {
            return controller.sixaxis_dual_left;
        }
        return controller.sixaxis_dual_right;
    case Core::HID::NpadStyleIndex::JoyconLeft:
        return controller.sixaxis_left;
    case Core::HID::NpadStyleIndex::JoyconRight:
        return controller.sixaxis_right;
    default:
        return controller.sixaxis_unknown;
    }
}

SixAxis::NpadControllerData& SixAxis::GetControllerFromHandle(
    const Core::HID::SixAxisSensorHandle& device_handle) {
    const auto npad_id = static_cast<Core::HID::NpadIdType>(device_handle.npad_id);
    return GetControllerFromNpadIdType(npad_id);
}

const SixAxis::NpadControllerData& SixAxis::GetControllerFromHandle(
    const Core::HID::SixAxisSensorHandle& device_handle) const {
    const auto npad_id = static_cast<Core::HID::NpadIdType>(device_handle.npad_id);
    return GetControllerFromNpadIdType(npad_id);
}

SixAxis::NpadControllerData& SixAxis::GetControllerFromNpadIdType(Core::HID::NpadIdType npad_id) {
    if (!IsNpadIdValid(npad_id)) {
        LOG_ERROR(Service_HID, "Invalid NpadIdType npad_id:{}", npad_id);
        npad_id = Core::HID::NpadIdType::Player1;
    }
    const auto npad_index = NpadIdTypeToIndex(npad_id);
    return controller_data[npad_index];
}

const SixAxis::NpadControllerData& SixAxis::GetControllerFromNpadIdType(
    Core::HID::NpadIdType npad_id) const {
    if (!IsNpadIdValid(npad_id)) {
        LOG_ERROR(Service_HID, "Invalid NpadIdType npad_id:{}", npad_id);
        npad_id = Core::HID::NpadIdType::Player1;
    }
    const auto npad_index = NpadIdTypeToIndex(npad_id);
    return controller_data[npad_index];
}

} // namespace Service::HID
