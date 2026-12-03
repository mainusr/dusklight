#include "dusk/gyro.h"
#include "dusk/ui/ui.hpp"
#include "d/actor/d_a_alink.h"

#include <algorithm>
#include <cmath>

#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif

#include <SDL3/SDL_gamepad.h>
#include <SDL3/SDL_init.h>
#include <SDL3/SDL_platform.h>
#include <SDL3/SDL_sensor.h>
#include <SDL3/SDL_video.h>

#if (defined(__APPLE__) && defined(TARGET_OS_IOS) && TARGET_OS_IOS && !TARGET_OS_TV && \
     !TARGET_OS_MACCATALYST) ||                                                        \
    (defined(SDL_PLATFORM_IOS) && !defined(SDL_PLATFORM_TVOS))
#define DUSK_IOS_NATIVE_GYRO_FALLBACK 1
#else
#define DUSK_IOS_NATIVE_GYRO_FALLBACK 0
#endif

namespace dusk::gyro {
namespace {
constexpr s32   kRollgoalTableMaxOffset = 6500;
constexpr float kGyroEmaAlphaMin = 0.05f;
constexpr float kGyroEmaAlphaMax = 1.0f;
// Smooth gravity separately so the yaw/roll blend doesn't twitch with raw accel noise.
constexpr float kGravityEmaAlpha = 0.1f;
constexpr float kMinGravityProjection = 0.2f;
// Let roll contribute more strongly as the pad approaches an upright posture.
constexpr float kRollAimBoostMax = 2.0f;

enum class GyroSource {
    None,
    Controller,
    IosDevice,
};

bool       s_sensor_enabled        = false;
bool       s_accel_enabled         = false;
bool       s_was_aiming            = false;
bool       s_have_gravity_baseline = false;
float      s_smooth_gx             = 0.0f;
float      s_smooth_gy             = 0.0f;
float      s_smooth_gz             = 0.0f;
float      s_gravity_y             = 0.0f;
float      s_gravity_z             = 0.0f;
float      s_baseline_gravity_y    = 0.0f;
float      s_baseline_gravity_z    = 0.0f;
float      s_yaw_rad               = 0.0f;
float      s_pitch_rad             = 0.0f;
float      s_roll_rad              = 0.0f;
s32        s_rollgoal_ax           = 0;
s32        s_rollgoal_az           = 0;
GyroSource s_active_source         = GyroSource::None;

void reset_gravity_baseline() {
    s_gravity_y = s_gravity_z = 0.0f;
    s_baseline_gravity_y = s_baseline_gravity_z = 0.0f;
    s_have_gravity_baseline = false;
}

void reset_filter_state() {
    s_smooth_gx = s_smooth_gy = s_smooth_gz = 0.0f;
    reset_gravity_baseline();
    s_was_aiming = false;
    s_yaw_rad = s_pitch_rad = s_roll_rad = 0.0f;
    s_rollgoal_ax = s_rollgoal_az = 0;
}

float apply_deadband(float v, float deadband_rad_s) {
    if (v > -deadband_rad_s && v < deadband_rad_s) {
        return 0.0f;
    }
    return v;
}

#if DUSK_IOS_NATIVE_GYRO_FALLBACK
constexpr int   kDeadGyroZeroThreshold = 20;
constexpr float kDeadGyroEpsilon       = 1e-6f;

SDL_Sensor*            s_ios_gyro_sensor           = nullptr;
SDL_Sensor*            s_ios_accel_sensor          = nullptr;
SDL_DisplayOrientation s_last_known_orientation    = SDL_ORIENTATION_LANDSCAPE;
SDL_Gamepad*           s_tracked_gamepad           = nullptr;
bool                   s_gamepad_gyro_seen_nonzero = false;
bool                   s_gamepad_gyro_dead         = false;
int                    s_gamepad_gyro_zero_polls   = 0;

SDL_Gamepad* get_port0_gamepad() {
    const s32 index = PADGetIndexForPort(PAD_CHAN0);
    if (index < 0) {
        return nullptr;
    }
    return PADGetSDLGamepadForIndex(static_cast<u32>(index));
}

void update_tracked_gamepad(SDL_Gamepad* gamepad) {
    if (gamepad == s_tracked_gamepad) {
        return;
    }
    s_tracked_gamepad = gamepad;
    s_gamepad_gyro_seen_nonzero = false;
    s_gamepad_gyro_dead = false;
    s_gamepad_gyro_zero_polls = 0;
    s_sensor_enabled = false;
    s_accel_enabled = false;
    if (s_active_source == GyroSource::Controller) {
        s_active_source = GyroSource::None;
        reset_gravity_baseline();
    }
}

void disable_controller_sensors(SDL_Gamepad* gamepad) {
    if (s_sensor_enabled) {
        if (gamepad != nullptr) {
            SDL_SetGamepadSensorEnabled(gamepad, SDL_SENSOR_GYRO, false);
        } else {
            PADSetSensorEnabled(PAD_CHAN0, PAD_SENSOR_GYRO, FALSE);
        }
        s_sensor_enabled = false;
    }
    if (s_accel_enabled) {
        if (gamepad != nullptr) {
            SDL_SetGamepadSensorEnabled(gamepad, SDL_SENSOR_ACCEL, false);
        } else {
            PADSetSensorEnabled(PAD_CHAN0, PAD_SENSOR_ACCEL, FALSE);
        }
        s_accel_enabled = false;
    }
}

void close_ios_sensors() {
    if (s_ios_gyro_sensor != nullptr) {
        SDL_CloseSensor(s_ios_gyro_sensor);
        s_ios_gyro_sensor = nullptr;
    }
    if (s_ios_accel_sensor != nullptr) {
        SDL_CloseSensor(s_ios_accel_sensor);
        s_ios_accel_sensor = nullptr;
    }
}

SDL_Sensor* open_ios_sensor(SDL_SensorType type, SDL_Sensor*& cached_sensor) {
    if (cached_sensor != nullptr) {
        return cached_sensor;
    }

    if (!SDL_WasInit(SDL_INIT_SENSOR)) {
        if (!SDL_InitSubSystem(SDL_INIT_SENSOR)) {
            return nullptr;
        }
    }

    int count = 0;
    SDL_SensorID* sensors = SDL_GetSensors(&count);
    if (sensors == nullptr) {
        return nullptr;
    }

    SDL_SensorID selected = 0;
    for (int i = 0; i < count; ++i) {
        if (SDL_GetSensorTypeForID(sensors[i]) == type) {
            selected = sensors[i];
            break;
        }
    }
    SDL_free(sensors);

    if (selected == 0) {
        return nullptr;
    }

    cached_sensor = SDL_OpenSensor(selected);
    return cached_sensor;
}

int orientation_quarter_turns(SDL_DisplayOrientation orientation) {
    switch (orientation) {
    case SDL_ORIENTATION_PORTRAIT:
        return 0;
    case SDL_ORIENTATION_LANDSCAPE:
        return 1;
    case SDL_ORIENTATION_PORTRAIT_FLIPPED:
        return 2;
    case SDL_ORIENTATION_LANDSCAPE_FLIPPED:
        return 3;
    default:
        return -1;
    }
}

void rotate_ios_sensor_to_display(f32 data[3]) {
    SDL_DisplayOrientation natural_orientation = SDL_ORIENTATION_PORTRAIT;
    SDL_DisplayOrientation current_orientation = SDL_ORIENTATION_UNKNOWN;

    const SDL_DisplayID display = SDL_GetPrimaryDisplay();
    if (display != 0) {
        const SDL_DisplayOrientation queried_natural = SDL_GetNaturalDisplayOrientation(display);
        if (orientation_quarter_turns(queried_natural) >= 0) {
            natural_orientation = queried_natural;
        }
        current_orientation = SDL_GetCurrentDisplayOrientation(display);
    }

    if (orientation_quarter_turns(current_orientation) >= 0) {
        s_last_known_orientation = current_orientation;
    } else {
        current_orientation = s_last_known_orientation;
    }

    const int natural_turns = orientation_quarter_turns(natural_orientation);
    const int current_turns = orientation_quarter_turns(current_orientation);
    if (natural_turns < 0 || current_turns < 0) {
        return;
    }

    const f32 x = data[0];
    const f32 y = data[1];
    switch ((current_turns - natural_turns + 4) % 4) {
    case 1:
        data[0] = -y;
        data[1] = x;
        break;
    case 2:
        data[0] = -x;
        data[1] = -y;
        break;
    case 3:
        data[0] = y;
        data[1] = -x;
        break;
    default:
        break;
    }
}

bool read_ios_sensor(SDL_SensorType type, SDL_Sensor*& cached_sensor, f32 out_data[3]) {
    SDL_Sensor* sensor = open_ios_sensor(type, cached_sensor);
    if (sensor == nullptr) {
        return false;
    }

    SDL_UpdateSensors();
    if (!SDL_GetSensorData(sensor, out_data, 3)) {
        return false;
    }

    rotate_ios_sensor_to_display(out_data);
    return true;
}

bool read_accel_sample(f32 out_accel[3]) {
    if (s_active_source == GyroSource::Controller) {
        SDL_Gamepad* gamepad = get_port0_gamepad();
        if (gamepad == nullptr) {
            return false;
        }
        if (!s_accel_enabled && SDL_GamepadHasSensor(gamepad, SDL_SENSOR_ACCEL) &&
            SDL_SetGamepadSensorEnabled(gamepad, SDL_SENSOR_ACCEL, true))
        {
            // We only need accel for the gravity-aware yaw/roll mix.
            s_accel_enabled = true;
        }
        if (!s_accel_enabled) {
            return false;
        }
        return SDL_GetGamepadSensorData(gamepad, SDL_SENSOR_ACCEL, out_accel, 3);
    }

    if (s_active_source == GyroSource::IosDevice) {
        return read_ios_sensor(SDL_SENSOR_ACCEL, s_ios_accel_sensor, out_accel);
    }

    return false;
}
#endif

void disable_pad_sensors() {
#if DUSK_IOS_NATIVE_GYRO_FALLBACK
    disable_controller_sensors(get_port0_gamepad());
    close_ios_sensors();
#else
    if (s_sensor_enabled) {
        PADSetSensorEnabled(PAD_CHAN0, PAD_SENSOR_GYRO, FALSE);
        s_sensor_enabled = false;
    }
    if (s_accel_enabled) {
        PADSetSensorEnabled(PAD_CHAN0, PAD_SENSOR_ACCEL, FALSE);
        s_accel_enabled = false;
    }
#endif
    s_active_source = GyroSource::None;
}
}  // namespace

bool s_sensor_keep_alive = false;
bool get_sensor_keep_alive() { return s_sensor_keep_alive; }
void set_sensor_keep_alive(bool value) { s_sensor_keep_alive = value; }

bool rollgoal_gyro_enabled() {
    return getSettings().game.enableGyroRollgoal;
}

bool queryGyroAimContext() {
    return getSettings().game.enableGyroAim.getValue() && dCamera_c::isAimActive();
}

bool readRawGyro(f32 out_gyro[3]) {
    if (out_gyro == nullptr) {
        return false;
    }

#if DUSK_IOS_NATIVE_GYRO_FALLBACK
    SDL_Gamepad* gamepad = get_port0_gamepad();
    update_tracked_gamepad(gamepad);

    const bool force_device = getSettings().game.forceDeviceGyro.getValue();
    const bool try_controller = !force_device &&
                                gamepad != nullptr &&
                                !s_gamepad_gyro_dead &&
                                SDL_GamepadHasSensor(gamepad, SDL_SENSOR_GYRO);

    if (try_controller) {
        bool controller_ok = s_sensor_enabled;
        if (!controller_ok) {
            controller_ok = SDL_SetGamepadSensorEnabled(gamepad, SDL_SENSOR_GYRO, true);
            if (controller_ok) {
                s_sensor_enabled = true;
            }
        }

        if (controller_ok) {
            f32 pad_gyro[3] = {0.0f, 0.0f, 0.0f};
            if (SDL_GetGamepadSensorData(gamepad, SDL_SENSOR_GYRO, pad_gyro, 3)) {
                const float mag =
                    std::fabs(pad_gyro[0]) + std::fabs(pad_gyro[1]) + std::fabs(pad_gyro[2]);
                if (mag > kDeadGyroEpsilon) {
                    s_gamepad_gyro_seen_nonzero = true;
                    s_gamepad_gyro_zero_polls = 0;
                } else if (!s_gamepad_gyro_seen_nonzero) {
                    ++s_gamepad_gyro_zero_polls;
                    if (s_gamepad_gyro_zero_polls >= kDeadGyroZeroThreshold) {
                        s_gamepad_gyro_dead = true;
                        disable_controller_sensors(gamepad);
                        controller_ok = false;
                    }
                }

                if (controller_ok) {
                    if (s_active_source != GyroSource::Controller) {
                        close_ios_sensors();
                        reset_gravity_baseline();
                        s_active_source = GyroSource::Controller;
                    }
                    out_gyro[0] = pad_gyro[0];
                    out_gyro[1] = pad_gyro[1];
                    out_gyro[2] = pad_gyro[2];
                    return true;
                }
            } else {
                disable_controller_sensors(gamepad);
            }
        } else {
            disable_controller_sensors(gamepad);
        }
    } else if (s_sensor_enabled || s_accel_enabled) {
        disable_controller_sensors(gamepad);
    }

    if (read_ios_sensor(SDL_SENSOR_GYRO, s_ios_gyro_sensor, out_gyro)) {
        if (s_active_source != GyroSource::IosDevice) {
            reset_gravity_baseline();
            s_active_source = GyroSource::IosDevice;
        }
        return true;
    }

    s_active_source = GyroSource::None;
    return false;
#else
    if (!s_sensor_enabled) {
        if (!PADHasSensor(PAD_CHAN0, PAD_SENSOR_GYRO)) {
            s_active_source = GyroSource::None;
            return false;
        }
        if (!PADSetSensorEnabled(PAD_CHAN0, PAD_SENSOR_GYRO, TRUE)) {
            s_active_source = GyroSource::None;
            return false;
        }
        s_sensor_enabled = true;
    }

    if (!PADGetSensorData(PAD_CHAN0, PAD_SENSOR_GYRO, out_gyro, 3)) {
        s_active_source = GyroSource::None;
        return false;
    }

    s_active_source = GyroSource::Controller;
    return true;
#endif
}

const char* activeSourceLabel() {
    switch (s_active_source) {
    case GyroSource::IosDevice:
        return "iOS Device";
    case GyroSource::Controller:
        return "Controller";
    case GyroSource::None:
    default:
        return "No Sensor";
    }
}

void read(float dt) {
    const bool aim_active = queryGyroAimContext();
    const bool aim_just_started = aim_active && !s_was_aiming;
    const bool aim_just_ended = !aim_active && s_was_aiming;
    s_was_aiming = aim_active;

#if DUSK_IOS_NATIVE_GYRO_FALLBACK
    update_tracked_gamepad(get_port0_gamepad());
#endif

    const bool viewer_gyro_active =
        getSettings().game.showInputViewer.getValue() &&
        getSettings().game.showInputViewerGyro.getValue();

    if (!s_sensor_keep_alive && !aim_active) {
        if (!viewer_gyro_active) {
            disable_pad_sensors();
        }
        reset_filter_state();
        return;
    }

    if (aim_just_started || aim_just_ended) {
        reset_gravity_baseline();
    }

    f32 gyro[3];
    if (!readRawGyro(gyro)) {
        return;
    }

#if !DUSK_IOS_NATIVE_GYRO_FALLBACK
    if (!s_accel_enabled && PADHasSensor(PAD_CHAN0, PAD_SENSOR_ACCEL) &&
        PADSetSensorEnabled(PAD_CHAN0, PAD_SENSOR_ACCEL, TRUE))
    {
        // We only need accel for the gravity-aware yaw/roll mix.
        s_accel_enabled = true;
    }
#endif

    const float smooth_alpha = kGyroEmaAlphaMax + getSettings().game.gyroSmoothing * (kGyroEmaAlphaMin - kGyroEmaAlphaMax);
    const float deadband = getSettings().game.gyroDeadband;

    s_smooth_gx += smooth_alpha * (gyro[0] - s_smooth_gx);
    s_smooth_gy += smooth_alpha * (gyro[1] - s_smooth_gy);
    s_smooth_gz += smooth_alpha * (gyro[2] - s_smooth_gz);

    const float pitch_rate = apply_deadband(s_smooth_gx, deadband);
    const float yaw_rate = apply_deadband(s_smooth_gy, deadband);
    const float roll_rate = apply_deadband(s_smooth_gz, deadband);

    s_pitch_rad = -pitch_rate * dt * getSettings().game.gyroSensitivityY;
    s_roll_rad  = roll_rate * dt * getSettings().game.gyroSensitivityX; // GYRO NOTE: Exposing Z sensitivity seems unusual, so I'm just using X

    float horizontal_rate = yaw_rate;
    if (aim_active) {
        f32 accel[3];
#if DUSK_IOS_NATIVE_GYRO_FALLBACK
        const bool have_accel = read_accel_sample(accel);
#else
        const bool have_accel =
            s_accel_enabled && (PADGetSensorData(PAD_CHAN0, PAD_SENSOR_ACCEL, accel, 3) == TRUE);
#endif
        if (have_accel) {
            if (!s_have_gravity_baseline) {
                s_gravity_y = accel[1];
                s_gravity_z = accel[2];
            } else {
                s_gravity_y += kGravityEmaAlpha * (accel[1] - s_gravity_y);
                s_gravity_z += kGravityEmaAlpha * (accel[2] - s_gravity_z);
            }

            // Compare the current gravity projection against the gravity vector from
            // aim start so the user's resting hold angle becomes the neutral baseline.
            const float gravity_yz_len = std::sqrt((s_gravity_y * s_gravity_y) + (s_gravity_z * s_gravity_z));
            if (gravity_yz_len >= kMinGravityProjection) {
                const float current_gravity_y = s_gravity_y / gravity_yz_len;
                const float current_gravity_z = s_gravity_z / gravity_yz_len;

                if (!s_have_gravity_baseline) {
                    s_baseline_gravity_y = current_gravity_y;
                    s_baseline_gravity_z = current_gravity_z;
                    s_have_gravity_baseline = true;
                }

                const float yaw_weight =
                    (s_baseline_gravity_y * current_gravity_y) + (s_baseline_gravity_z * current_gravity_z);
                const float roll_weight =
                    (s_baseline_gravity_y * current_gravity_z) - (s_baseline_gravity_z * current_gravity_y);
                const float roll_mix = std::fabs(roll_weight);
                const float roll_boost = 1.0f + (roll_mix * (kRollAimBoostMax - 1.0f));
                horizontal_rate = (yaw_rate * yaw_weight) + (roll_rate * roll_weight * roll_boost);
            }
        }
    }

    s_yaw_rad = horizontal_rate * dt * getSettings().game.gyroSensitivityX;

    s_pitch_rad = getSettings().game.gyroInvertPitch ? -s_pitch_rad : s_pitch_rad;
    s_yaw_rad = getSettings().game.gyroInvertYaw ? -s_yaw_rad : s_yaw_rad;
    s_yaw_rad = getSettings().game.enableMirrorMode ? -s_yaw_rad : s_yaw_rad;
}

void getAimDeltas(float& out_yaw, float& out_pitch) {
    out_yaw = s_yaw_rad;
    out_pitch = s_pitch_rad;
}

void rollgoalTick(bool play_active, s16 camera_yaw) {
    if (!play_active) {
        reset_filter_state();
        return;
    }

    float pitch_rad = -s_pitch_rad * getSettings().game.gyroSensitivityRollgoal;
    float roll_rad = s_roll_rad * getSettings().game.gyroSensitivityRollgoal;
    roll_rad = getSettings().game.enableMirrorMode ? -roll_rad : roll_rad;

    s_rollgoal_az += cM_rad2s(roll_rad);
    cXyz in(roll_rad, 0.0f, pitch_rad);
    cXyz out;
    cMtx_YrotS(*calc_mtx, -camera_yaw);
    MtxPosition(&in, &out);

    s_rollgoal_ax += cM_rad2s(out.z);
    s_rollgoal_az += cM_rad2s(out.x);
    s_rollgoal_ax = std::clamp(s_rollgoal_ax, -kRollgoalTableMaxOffset, kRollgoalTableMaxOffset);
    s_rollgoal_az = std::clamp(s_rollgoal_az, -kRollgoalTableMaxOffset, kRollgoalTableMaxOffset);
}

void rollgoalTableOffset(s16& out_ax, s16& out_az) {
    out_ax = static_cast<s16>(s_rollgoal_ax);
    out_az = static_cast<s16>(s_rollgoal_az);
}
}  // namespace dusk::gyro
