#include "balance_controller.h"

#include <float.h>
#include <stddef.h>

#define MIN_CONTROL_DT_SECONDS 0.001f
#define MAX_CONTROL_DT_SECONDS 0.05f

static bool is_finite(float value)
{
    return value == value && value <= FLT_MAX && value >= -FLT_MAX;
}

static float clamp(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

static bool valid_dt(float dt_seconds)
{
    return is_finite(dt_seconds) &&
           dt_seconds >= MIN_CONTROL_DT_SECONDS &&
           dt_seconds <= MAX_CONTROL_DT_SECONDS;
}

bool balance_filter_init(BalanceComplementaryFilter *filter, float alpha)
{
    if (filter == NULL || !is_finite(alpha) || alpha < 0.0f || alpha >= 1.0f) {
        return false;
    }

    filter->alpha = alpha;
    filter->pitch_deg = 0.0f;
    filter->initialized = false;
    return true;
}

bool balance_filter_update(BalanceComplementaryFilter *filter,
                           float accel_pitch_deg,
                           float gyro_pitch_rate_dps,
                           float dt_seconds,
                           float *pitch_deg)
{
    if (filter == NULL || pitch_deg == NULL ||
        !is_finite(accel_pitch_deg) || !is_finite(gyro_pitch_rate_dps) ||
        !valid_dt(dt_seconds) || !is_finite(filter->alpha) ||
        filter->alpha < 0.0f || filter->alpha >= 1.0f) {
        return false;
    }

    if (!filter->initialized) {
        filter->pitch_deg = accel_pitch_deg;
        filter->initialized = true;
    } else {
        filter->pitch_deg = filter->alpha *
                                (filter->pitch_deg + gyro_pitch_rate_dps * dt_seconds) +
                            (1.0f - filter->alpha) * accel_pitch_deg;
    }

    if (!is_finite(filter->pitch_deg)) {
        filter->initialized = false;
        return false;
    }

    *pitch_deg = filter->pitch_deg;
    return true;
}

bool balance_controller_init(BalanceController *controller,
                             const BalanceControllerConfig *config)
{
    if (controller == NULL || config == NULL ||
        !is_finite(config->angle_kp) || config->angle_kp < 0.0f ||
        !is_finite(config->angle_ki) || config->angle_ki < 0.0f ||
        !is_finite(config->angle_kd) || config->angle_kd < 0.0f ||
        !is_finite(config->speed_kp) || config->speed_kp < 0.0f ||
        !is_finite(config->speed_ki) || config->speed_ki < 0.0f ||
        !is_finite(config->max_pwm) || config->max_pwm <= 0.0f ||
        config->max_pwm > 32767.0f ||
        !is_finite(config->max_tilt_deg) || config->max_tilt_deg <= 0.0f ||
        config->max_tilt_deg > 90.0f ||
        !is_finite(config->max_speed_angle_deg) ||
        config->max_speed_angle_deg <= 0.0f ||
        config->max_speed_angle_deg >= config->max_tilt_deg ||
        !is_finite(config->max_angle_integral) ||
        config->max_angle_integral < 0.0f ||
        !is_finite(config->max_speed_integral) ||
        config->max_speed_integral < 0.0f) {
        return false;
    }

    controller->config = *config;
    balance_controller_reset(controller);
    return true;
}

void balance_controller_reset(BalanceController *controller)
{
    if (controller != NULL) {
        controller->angle_integral = 0.0f;
        controller->speed_integral = 0.0f;
    }
}

int16_t balance_controller_update(BalanceController *controller,
                                  float pitch_deg,
                                  float pitch_rate_dps,
                                  float speed,
                                  float target_speed,
                                  float dt_seconds)
{
    float speed_error;
    float speed_integral;
    float speed_angle;
    float angle_target;
    float angle_error;
    float angle_integral;
    float output;

    if (controller == NULL) {
        return 0;
    }

    if (!is_finite(pitch_deg) || !is_finite(pitch_rate_dps) ||
        !is_finite(speed) || !is_finite(target_speed) || !valid_dt(dt_seconds)) {
        balance_controller_reset(controller);
        return 0;
    }

    if (pitch_deg >= controller->config.max_tilt_deg ||
        pitch_deg <= -controller->config.max_tilt_deg) {
        balance_controller_reset(controller);
        return 0;
    }

    speed_error = target_speed - speed;
    if (!is_finite(speed_error)) {
        balance_controller_reset(controller);
        return 0;
    }
    speed_integral = clamp(controller->speed_integral + speed_error * dt_seconds,
                           controller->config.max_speed_integral);
    speed_angle = controller->config.speed_kp * speed_error +
                  controller->config.speed_ki * speed_integral;
    if (!is_finite(speed_integral) || !is_finite(speed_angle)) {
        balance_controller_reset(controller);
        return 0;
    }
    if ((speed_angle > controller->config.max_speed_angle_deg && speed_error > 0.0f) ||
        (speed_angle < -controller->config.max_speed_angle_deg && speed_error < 0.0f)) {
        speed_integral = controller->speed_integral;
        speed_angle = controller->config.speed_kp * speed_error +
                      controller->config.speed_ki * speed_integral;
    } else {
        controller->speed_integral = speed_integral;
    }

    angle_target = clamp(speed_angle, controller->config.max_speed_angle_deg);
    angle_error = angle_target - pitch_deg;
    angle_integral = clamp(controller->angle_integral + angle_error * dt_seconds,
                           controller->config.max_angle_integral);
    if (!is_finite(angle_error) || !is_finite(angle_integral)) {
        balance_controller_reset(controller);
        return 0;
    }
    output = controller->config.angle_kp * angle_error +
             controller->config.angle_ki * angle_integral -
             controller->config.angle_kd * pitch_rate_dps;
    if (!is_finite(output)) {
        balance_controller_reset(controller);
        return 0;
    }

    if ((output > controller->config.max_pwm && angle_error > 0.0f) ||
        (output < -controller->config.max_pwm && angle_error < 0.0f)) {
        angle_integral = controller->angle_integral;
        output = controller->config.angle_kp * angle_error +
                 controller->config.angle_ki * angle_integral -
                 controller->config.angle_kd * pitch_rate_dps;
        if (!is_finite(output)) {
            balance_controller_reset(controller);
            return 0;
        }
    } else {
        controller->angle_integral = angle_integral;
    }

    output = clamp(output, controller->config.max_pwm);
    return (int16_t)(output >= 0.0f ? output + 0.5f : output - 0.5f);
}
