#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float alpha;
    float pitch_deg;
    bool initialized;
} BalanceComplementaryFilter;

typedef struct {
    float angle_kp;
    float angle_ki;
    float angle_kd;
    float speed_kp;
    float speed_ki;
    float max_pwm;
    float max_tilt_deg;
    float max_speed_angle_deg;
    float max_angle_integral;
    float max_speed_integral;
} BalanceControllerConfig;

typedef struct {
    BalanceControllerConfig config;
    float angle_integral;
    float speed_integral;
} BalanceController;

bool balance_filter_init(BalanceComplementaryFilter *filter, float alpha);
bool balance_filter_update(BalanceComplementaryFilter *filter,
                           float accel_pitch_deg,
                           float gyro_pitch_rate_dps,
                           float dt_seconds,
                           float *pitch_deg);

bool balance_controller_init(BalanceController *controller,
                             const BalanceControllerConfig *config);
int16_t balance_controller_update(BalanceController *controller,
                                  float pitch_deg,
                                  float pitch_rate_dps,
                                  float speed,
                                  float target_speed,
                                  float dt_seconds);
void balance_controller_reset(BalanceController *controller);

#endif
