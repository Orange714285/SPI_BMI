#pragma once

#include <cstdint>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#include <Eigen/Core>

#include "spi_bmi055_protocol.hpp"

// Compatibility facade: the public shape is retained for the established
// acquisition/attitude architecture; PCB V1.0 is backed by an MPU-6500.
class BMI055
{
public:
    ~BMI055();
    // 生命周期
    bool BMI055_init();
    bool BMI055_stop();

    // 加速度计配置与状态
    bool acc_read_chip_id(uint8_t& acc_chip_id);
    bool acc_self_test();
    bool acc_config_drdy();
    bool acc_set_data_output_unfiltered();
    bool acc_set_measuring_range();
    bool acc_set_data_refresh_frequency();
    bool acc_wait_for_new_info();

    // 加速度计数据读取，单位为 mg
    bool acc_get_accd_x_mg();
    bool acc_get_accd_y_mg();
    bool acc_get_accd_z_mg();
    bool acc_get_accd_all_mg();
    // MPU-6500 原子读取：一次 SPI burst 同时取得同一寄存器快照中的六轴数据。
    bool imu_get_all_data();
    float acc_get_mg(uint8_t lsb, uint8_t msb);

    // 陀螺仪配置与状态
    bool gyr_self_test();
    bool gyr_config_drdy();
    bool gyr_set_data_output_unfiltered();
    bool gyr_set_data_refresh_frequency();
    bool gyr_wait_for_new_info();
    bool gyr_measure_zero_bias();

    // 陀螺仪数据读取，单位为度每秒（dps）
    bool gyr_get_rate_x_deg_per_s();
    bool gyr_get_rate_y_deg_per_s();
    bool gyr_get_rate_z_deg_per_s();
    bool gyr_get_rate_all_dps();
    float gyr_get_deg_per_s(uint8_t lsb, uint8_t msb);

    // 三轴测量结果，分量顺序为 X、Y、Z
    Eigen::Vector3f m_acc_imu_accd_mg = Eigen::Vector3f::Zero();
    Eigen::Vector3f m_gyr_rate_raw_dps = Eigen::Vector3f::Zero();
    Eigen::Vector3f m_gyr_rate_dps = Eigen::Vector3f::Zero();
    Eigen::Vector3f m_gyr_bias_dps = Eigen::Vector3f::Zero();
    Eigen::Matrix3f m_acc_calibration_matrix = Eigen::Matrix3f::Zero();
    Eigen::Vector3f m_acc_calibration_bias = Eigen::Vector3f::Zero();
    // 运行状态与底层通信
    int index = 0;
    SPI_BMI055_Protocol m_spi;

private:
    bool imu_read_hardware(Eigen::Vector3f& acc_mg, Eigen::Vector3f& gyro_raw_dps);
    bool start_acquisition();
    void acquisition_loop();

    std::atomic<bool> m_acquisition_running{false};
    std::thread m_acquisition_thread;
    std::mutex m_sample_mutex;
    std::condition_variable m_sample_cv;
    Eigen::Vector3f m_latest_acc_mg = Eigen::Vector3f::Zero();
    Eigen::Vector3f m_latest_gyro_raw_dps = Eigen::Vector3f::Zero();
    uint64_t m_sample_sequence = 0;
    uint64_t m_delivered_sequence = 0;
    std::atomic<uint64_t> m_acquisition_samples{0};
    std::chrono::steady_clock::time_point m_acquisition_started_at{};
};
