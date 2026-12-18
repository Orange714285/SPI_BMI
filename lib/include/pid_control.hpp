#pragma once

#include "servo_driver.hpp"

#include <array>

class CascadedPIDController {
public:
    CascadedPIDController();

    // 顺序：左上、右上、右下、左下。
    // init_* 为初始化/开控前中值；control_* 为开控后叠加控制量的中值。
    bool initialize_servos(int init_left_upper_us, int init_right_upper_us,
                           int init_right_lower_us, int init_left_lower_us,
                           int control_left_upper_us, int control_right_upper_us,
                           int control_right_lower_us, int control_left_lower_us);
    // 左上、左下、右下、右上依次执行：-200 us、+200 us、归中；动作间隔 0.2 s。
    bool servo_self_test();

    // 目标顺序：x/y/z 角速度前馈（deg/s），roll/pitch/yaw 姿态目标（deg）。
    bool control(float target_x_rate, float target_y_rate, float target_z_rate,
                 float target_roll, float target_pitch, float target_yaw,
                 float gyro_x, float gyro_y, float gyro_z,
                 float roll, float pitch, float yaw,
                 float dt, bool stage_two, float output_scale);

    // 顺序均为 roll/yaw/pitch（索引 0/1/2）；外环单位 deg/s，内环单位 us。
    const std::array<float, 3>& pid_outer_outputs() const {
        return pid_outer_outputs_;
    }
    const std::array<float, 3>& pid_inner_outputs() const {
        return pid_inner_outputs_;
    }
    // 四舵实际采用的脉宽增量（经过限幅），顺序与舵机驱动一致，单位 us。
    const std::array<float, 4>& servo_deltas_us() const {
        return servo_deltas_us_;
    }
    PigpioServoDriver servo_driver_;
    // 开控前保持的中位（初始化/自检使用）。
    std::array<int, 4> init_center_us_{{1500, 1500, 1500, 1500}};
    // 开控后控制输出叠加的中位。
    std::array<int, 4> control_center_us_{{1500, 1500, 1500, 1500}};
private:
    float calculate_pid(int index, float error, float dt,
                        const std::array<float, 3>& kp,
                        const std::array<float, 3>& ki,
                        const std::array<float, 3>& kd,
                        std::array<float, 3>& integral,
                        std::array<float, 3>& last_error);

    // 索引：0=roll(x)，1=yaw(z)，2=pitch(y)。
    std::array<float, 3> angle_integral_{};
    std::array<float, 3> angle_last_error_{};
    std::array<float, 3> rate_integral_{};
    std::array<float, 3> rate_last_error_{};
    std::array<float, 3> pid_outer_outputs_{};
    std::array<float, 3> pid_inner_outputs_{};
    std::array<float, 4> servo_deltas_us_{};
};
