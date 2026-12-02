# STM32F103C8T6 平衡小车

此仓库提供平衡控制核心，适用于 STM32F103C8T6 小车。当前代码不依赖 HAL，可直接加入 STM32CubeIDE/CubeMX 生成的 C 工程：

- `Core/Inc/balance_controller.h`：互补滤波器与控制器接口。
- `Core/Src/balance_controller.c`：互补滤波、速度 PI 与倾角 PID 控制逻辑。

## 硬件与工程接入

控制核心不假设具体引脚或电机驱动板。主控工程需自行配置 MPU6050（或提供等效姿态数据）、电机驱动 PWM/方向 GPIO 和可选的轮速编码器。建议使用 TB6612FNG 一类双 H 桥驱动，并确认电机电源与逻辑电源共地。

在固定的 5 ms 控制周期中，读取 IMU 加速度计俯仰角、陀螺仪俯仰角速度以及轮速，再调用滤波和控制器。下面的数值仅示范接口用法，PID 参数必须根据车体、电机和 PWM 范围实测整定；开始调试时将车轮架空并设置较小的 `max_pwm`。

```c
#include "balance_controller.h"

static BalanceComplementaryFilter pitch_filter;
static BalanceController controller;
static const BalanceControllerConfig config = {
    .angle_kp = 0.0f,             /* 按车体整定 */
    .angle_ki = 0.0f,
    .angle_kd = 0.0f,
    .speed_kp = 0.0f,
    .speed_ki = 0.0f,
    .max_pwm = 300.0f,             /* 不超过电机 PWM 满量程 */
    .max_tilt_deg = 35.0f,         /* 超出后停止输出并清除积分 */
    .max_speed_angle_deg = 8.0f,
    .max_angle_integral = 100.0f,
    .max_speed_integral = 100.0f
};

void balance_init(void)
{
    (void)balance_filter_init(&pitch_filter, 0.98f);
    (void)balance_controller_init(&controller, &config);
}

void balance_step(float accel_pitch_deg, float gyro_pitch_rate_dps,
                  float wheel_speed, float target_speed)
{
    float pitch_deg;
    if (balance_filter_update(&pitch_filter, accel_pitch_deg,
                              gyro_pitch_rate_dps, 0.005f, &pitch_deg)) {
        int16_t motor_command = balance_controller_update(
            &controller, pitch_deg, gyro_pitch_rate_dps,
            wheel_speed, target_speed, 0.005f);
        /* 将 motor_command 的符号映射到方向 GPIO，绝对值映射到 PWM。 */
    }
}
```

使用前请按传感器安装方向修正角度/角速度正负号，并通过编码器标定速度单位。控制器要求 `dt_seconds` 在 1–50 ms 范围内；超出安全倾角、输入无效或周期异常时会返回零 PWM。该核心不会自动处理传感器通信错误，因此应用层也应在 IMU/编码器读取失败时停止电机。
