#pragma once

#include <array>
#include <atomic>
#include <mutex>
#include <thread>

class PigpioServoDriver {
public:
    // V1.0：内部通道顺序固定为左上、右上、右下、左下，使用 BCM GPIO 编号。
    static constexpr std::array<unsigned, 4> GPIO_PINS{{27, 12, 13, 18}};

    PigpioServoDriver();
    ~PigpioServoDriver();
    PigpioServoDriver(const PigpioServoDriver&) = delete;
    PigpioServoDriver& operator=(const PigpioServoDriver&) = delete;

    bool is_ready() const { return ready_; }
    bool write_pulsewidths(const std::array<int, 4>& pulsewidth_us);
    // 停止 PWM 输出并使舵机失能。
    void disable();

private:
    void pwm_loop();

    bool ready_ = false;
    std::atomic<bool> running_{false};
    std::atomic<bool> has_command_{false};
    std::array<int, 4> latest_pulsewidth_us_{{1500, 1500, 1500, 1500}};
    std::mutex pulsewidth_mutex_;
    std::thread pwm_thread_;
};
