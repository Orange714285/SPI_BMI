#include "bmi055_driver.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <thread>

#include "tools/buzzer.hpp"

namespace {
// MPU-6500 register map. The public BMI055-shaped API is deliberately kept so
// the acquisition/control architecture above this hardware boundary is stable.
constexpr uint8_t kSmplrtDiv = 0x19;
constexpr uint8_t kConfig = 0x1A;
constexpr uint8_t kGyroConfig = 0x1B;
constexpr uint8_t kAccelConfig = 0x1C;
constexpr uint8_t kAccelConfig2 = 0x1D;
constexpr uint8_t kIntPinCfg = 0x37;
constexpr uint8_t kIntEnable = 0x38;
constexpr uint8_t kAccelXoutH = 0x3B;
constexpr uint8_t kGyroXoutH = 0x43;
constexpr uint8_t kUserCtrl = 0x6A;
constexpr uint8_t kPwrMgmt1 = 0x6B;
constexpr uint8_t kPwrMgmt2 = 0x6C;
constexpr uint8_t kWhoAmI = 0x75;
constexpr uint8_t kExpectedWhoAmI = 0x70;
constexpr float kAccelMgPerLsb = 1000.0f / 4096.0f; // FS_SEL=2, +/-8 g
constexpr float kGyroDpsPerLsb = 1.0f / 16.4f;      // FS_SEL=3, +/-2000 dps

bool write_reg(SPI_BMI055_Protocol& spi, uint8_t reg, uint8_t value)
{
    return spi.spi_gyro_start() && spi.spi_swap_byte(reg & 0x7F)
        && spi.spi_swap_byte(value) && spi.spi_stop();
}

bool read_regs(SPI_BMI055_Protocol& spi, uint8_t reg, uint8_t* data, std::size_t size)
{
    uint8_t ignored = 0;
    if (!spi.spi_gyro_start() || !spi.spi_swap_byte(reg | 0x80, ignored)) return false;
    for (std::size_t i = 0; i < size; ++i) {
        if (!spi.spi_swap_byte(0, data[i])) return false;
    }
    return spi.spi_stop();
}

int16_t be_i16(uint8_t msb, uint8_t lsb)
{
    return static_cast<int16_t>((static_cast<uint16_t>(msb) << 8) | lsb);
}
}

bool BMI055::BMI055_init()
{
    if (!m_spi.spi_init()) return false;
    // Reset, wake on the X gyro PLL, enable every axis, then force SPI-only mode.
    if (!write_reg(m_spi, kPwrMgmt1, 0x80)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (!write_reg(m_spi, kPwrMgmt1, 0x01)
        || !write_reg(m_spi, kPwrMgmt2, 0x00)
        || !write_reg(m_spi, kUserCtrl, 0x10)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    if (!acc_self_test() || !gyr_self_test()
        || !acc_set_data_output_unfiltered() || !gyr_set_data_output_unfiltered()
        || !acc_set_measuring_range()
        || !acc_set_data_refresh_frequency() || !gyr_set_data_refresh_frequency()
        || !acc_config_drdy() || !gyr_config_drdy()) return false;

    // BMI055 calibration constants do not transfer to the new MPU-6500.
    m_acc_calibration_matrix = Eigen::Matrix3f::Identity();
    m_acc_calibration_bias = Eigen::Vector3f::Zero();
    if (!gyr_measure_zero_bias()) return false;
    return start_acquisition();
}

BMI055::~BMI055() { BMI055_stop(); }

bool BMI055::BMI055_stop()
{
    const bool was_running = m_acquisition_running.exchange(false);
    m_sample_cv.notify_all();
    if (m_acquisition_thread.joinable()) m_acquisition_thread.join();
    if (was_running) {
        const double seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - m_acquisition_started_at).count();
        const auto samples = m_acquisition_samples.load();
        if (seconds > 0.0) {
            std::cerr << "[INFO] MPU-6500 acquisition: " << samples << " samples / "
                      << seconds << " s = " << (samples / seconds) << " Hz\n";
        }
    }
    return true;
}

bool BMI055::acc_read_chip_id(uint8_t& id)
{
    return read_regs(m_spi, kWhoAmI, &id, 1);
}

bool BMI055::acc_self_test()
{
    uint8_t id = 0;
    if (!acc_read_chip_id(id) || id != kExpectedWhoAmI) {
        std::cerr << "[ERROR] MPU-6500 WHO_AM_I expected 0x70, got 0x"
                  << std::hex << static_cast<unsigned>(id) << std::dec << '\n';
        return false;
    }
    std::cerr << "[INFO] MPU-6500 identity check passed\n";
    return true;
}

// A single WHO_AM_I check replaces the old BMI055's two-die BIST entry points.
bool BMI055::gyr_self_test()
{
    uint8_t id = 0;
    return acc_read_chip_id(id) && id == kExpectedWhoAmI;
}

bool BMI055::acc_config_drdy()
{
    // Active-high, push-pull, 50 us data-ready pulse on the sole INT pin.
    return write_reg(m_spi, kIntPinCfg, 0x00)
        && write_reg(m_spi, kIntEnable, 0x01);
}

bool BMI055::gyr_config_drdy()
{
    // MPU-6500 accelerometer and gyro share the same DATA_RDY interrupt.
    return true;
}

bool BMI055::acc_set_data_output_unfiltered()
{
    // ACCEL_FCHOICE_B=1: bypass accelerometer DLPF, maximum 4 kHz ODR.
    return write_reg(m_spi, kAccelConfig2, 0x08);
}

bool BMI055::gyr_set_data_output_unfiltered()
{
    // DLPF_CFG=7: 3600 Hz bandwidth, 8 kHz gyro ODR.
    // This is a light hardware DLPF, not a full bypass.
    return write_reg(m_spi, kConfig, 0x07);
}

bool BMI055::acc_set_measuring_range()
{
    return write_reg(m_spi, kAccelConfig, 0x10); // AFS_SEL=2, +/-8 g
}

bool BMI055::acc_set_data_refresh_frequency()
{
    // DLPF_CFG=7 sets the gyro to 8 kHz ODR. Keep SMPLRT_DIV unchanged;
    // the acquisition path decimates the 8 kHz DRDY 4:1 to 2 kHz.
    return write_reg(m_spi, kSmplrtDiv, 0);
}

bool BMI055::gyr_set_data_refresh_frequency()
{
    // FS_SEL=3, FCHOICE_B=00: DLPF enabled at 8 kHz ODR.
    // The acquisition thread decimates it 4:1 to the 2 kHz publication rate.
    return write_reg(m_spi, kGyroConfig, 0x18);
}

bool BMI055::acc_wait_for_new_info()
{
    if (m_acquisition_running.load()) {
        std::unique_lock<std::mutex> lock(m_sample_mutex);
        const bool ready = m_sample_cv.wait_for(
            lock, std::chrono::seconds(1), [this] {
                return m_sample_sequence != m_delivered_sequence
                    || !m_acquisition_running.load();
            });
        if (!ready || !m_acquisition_running.load()) return false;
        m_delivered_sequence = m_sample_sequence;
        return true;
    }
    return m_spi.wait_for_acc_drdy(1000000000LL);
}

bool BMI055::gyr_wait_for_new_info()
{
    return acc_wait_for_new_info();
}

float BMI055::acc_get_mg(uint8_t lsb, uint8_t msb)
{
    return static_cast<float>(be_i16(msb, lsb)) * kAccelMgPerLsb;
}

bool BMI055::acc_get_accd_all_mg()
{
    uint8_t b[6]{};
    if (!read_regs(m_spi, kAccelXoutH, b, sizeof(b))) return false;
    m_acc_imu_accd_mg << be_i16(b[0], b[1]) * kAccelMgPerLsb,
                         be_i16(b[2], b[3]) * kAccelMgPerLsb,
                         be_i16(b[4], b[5]) * kAccelMgPerLsb;
    m_acc_imu_accd_mg = m_acc_calibration_matrix
        * (m_acc_imu_accd_mg + m_acc_calibration_bias);
    return true;
}

bool BMI055::imu_get_all_data()
{
    if (m_acquisition_running.load()) {
        std::lock_guard<std::mutex> lock(m_sample_mutex);
        m_acc_imu_accd_mg = m_latest_acc_mg;
        m_gyr_rate_raw_dps = m_latest_gyro_raw_dps;
        m_gyr_rate_dps = m_gyr_rate_raw_dps - m_gyr_bias_dps;
        return true;
    }

    if (!imu_read_hardware(m_acc_imu_accd_mg, m_gyr_rate_raw_dps)) return false;
    m_gyr_rate_dps = m_gyr_rate_raw_dps - m_gyr_bias_dps;
    return true;
}

bool BMI055::imu_read_hardware(
    Eigen::Vector3f& acc_mg, Eigen::Vector3f& gyro_raw_dps)
{
    // ACCEL_XOUT_H..GYRO_ZOUT_L are contiguous: accel(6), temperature(2), gyro(6).
    // One transaction avoids the temporal skew of the old two-read path.
    uint8_t b[14]{};
    if (!read_regs(m_spi, kAccelXoutH, b, sizeof(b))) return false;

    acc_mg << be_i16(b[0], b[1]) * kAccelMgPerLsb,
              be_i16(b[2], b[3]) * kAccelMgPerLsb,
              be_i16(b[4], b[5]) * kAccelMgPerLsb;
    acc_mg = m_acc_calibration_matrix * (acc_mg + m_acc_calibration_bias);

    gyro_raw_dps << be_i16(b[8], b[9]) * kGyroDpsPerLsb,
                    be_i16(b[10], b[11]) * kGyroDpsPerLsb,
                    be_i16(b[12], b[13]) * kGyroDpsPerLsb;
    return true;
}

bool BMI055::start_acquisition()
{
    m_acquisition_samples.store(0);
    m_acquisition_started_at = std::chrono::steady_clock::now();
    m_acquisition_running.store(true);
    try {
        m_acquisition_thread = std::thread(&BMI055::acquisition_loop, this);
    } catch (...) {
        m_acquisition_running.store(false);
        return false;
    }
    return true;
}

void BMI055::acquisition_loop()
{
    constexpr int kDrdyDecimation = 4; // 8 kHz DRDY / 4 = unified 2 kHz
    int drdy_divider = 0;
    while (m_acquisition_running.load()) {
        if (!m_spi.wait_for_gyr_drdy(100000000LL)) continue;
        if (++drdy_divider < kDrdyDecimation) continue;
        drdy_divider = 0;
        Eigen::Vector3f acc;
        Eigen::Vector3f gyro;
        if (!imu_read_hardware(acc, gyro)) {
            m_acquisition_running.store(false);
            m_sample_cv.notify_all();
            return;
        }
        {
            std::lock_guard<std::mutex> lock(m_sample_mutex);
            m_latest_acc_mg = acc;
            m_latest_gyro_raw_dps = gyro;
            ++m_sample_sequence;
        }
        m_acquisition_samples.fetch_add(1, std::memory_order_relaxed);
        m_sample_cv.notify_one();
    }
}

bool BMI055::acc_get_accd_x_mg() {
    const float old_y = m_acc_imu_accd_mg.y(), old_z = m_acc_imu_accd_mg.z();
    if (!acc_get_accd_all_mg()) return false;
    m_acc_imu_accd_mg.y() = old_y; m_acc_imu_accd_mg.z() = old_z; return true;
}
bool BMI055::acc_get_accd_y_mg() {
    const float old_x = m_acc_imu_accd_mg.x(), old_z = m_acc_imu_accd_mg.z();
    if (!acc_get_accd_all_mg()) return false;
    m_acc_imu_accd_mg.x() = old_x; m_acc_imu_accd_mg.z() = old_z; return true;
}
bool BMI055::acc_get_accd_z_mg() {
    const float old_x = m_acc_imu_accd_mg.x(), old_y = m_acc_imu_accd_mg.y();
    if (!acc_get_accd_all_mg()) return false;
    m_acc_imu_accd_mg.x() = old_x; m_acc_imu_accd_mg.y() = old_y; return true;
}

float BMI055::gyr_get_deg_per_s(uint8_t lsb, uint8_t msb)
{
    return static_cast<float>(be_i16(msb, lsb)) * kGyroDpsPerLsb;
}

bool BMI055::gyr_get_rate_all_dps()
{
    uint8_t b[6]{};
    if (!read_regs(m_spi, kGyroXoutH, b, sizeof(b))) return false;
    m_gyr_rate_raw_dps << be_i16(b[0], b[1]) * kGyroDpsPerLsb,
                          be_i16(b[2], b[3]) * kGyroDpsPerLsb,
                          be_i16(b[4], b[5]) * kGyroDpsPerLsb;
    m_gyr_rate_dps = m_gyr_rate_raw_dps - m_gyr_bias_dps;
    return true;
}

bool BMI055::gyr_get_rate_x_deg_per_s() {
    const float old_y = m_gyr_rate_dps.y(), old_z = m_gyr_rate_dps.z();
    if (!gyr_get_rate_all_dps()) return false;
    m_gyr_rate_dps.y() = old_y; m_gyr_rate_dps.z() = old_z; return true;
}
bool BMI055::gyr_get_rate_y_deg_per_s() {
    const float old_x = m_gyr_rate_dps.x(), old_z = m_gyr_rate_dps.z();
    if (!gyr_get_rate_all_dps()) return false;
    m_gyr_rate_dps.x() = old_x; m_gyr_rate_dps.z() = old_z; return true;
}
bool BMI055::gyr_get_rate_z_deg_per_s() {
    const float old_x = m_gyr_rate_dps.x(), old_y = m_gyr_rate_dps.y();
    if (!gyr_get_rate_all_dps()) return false;
    m_gyr_rate_dps.x() = old_x; m_gyr_rate_dps.y() = old_y; return true;
}

bool BMI055::gyr_measure_zero_bias()
{
    constexpr int sample_count = 5000; // about 1.25 seconds at unified 4 kHz
    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    Eigen::Vector3f sum_sq = Eigen::Vector3f::Zero();
    m_gyr_bias_dps.setZero();
    std::cerr << "[INFO] MPU-6500 gyro bias: keep the board stationary for 5000 samples"
              << " (about 1.25 seconds)\n";
    Buzzer buzzer;
    buzzer.beep(30, 200);
    for (int i = 0; i < sample_count; ++i) {
        // Hardware DATA_RDY is 8 kHz with DLPF_CFG=7. Consume 2 edges
        // for each read so zero-bias sampling stays at 4 kHz.
        constexpr int kDrdyDecimation = 2;
        for (int edge = 0; edge < kDrdyDecimation; ++edge)
        {
            if (!gyr_wait_for_new_info()) return false;
        }
        if (!imu_get_all_data()) return false;
        sum += m_gyr_rate_raw_dps;
        sum_sq += m_gyr_rate_raw_dps.cwiseProduct(m_gyr_rate_raw_dps);
    }
    m_gyr_bias_dps = sum / static_cast<float>(sample_count);
    const Eigen::Vector3f variance = sum_sq / static_cast<float>(sample_count)
        - m_gyr_bias_dps.cwiseProduct(m_gyr_bias_dps);
    const Eigen::Vector3f stddev = variance.cwiseMax(0.0f).cwiseSqrt();
    buzzer.beep(30, 200);
    std::cerr << "[INFO] MPU-6500 gyro bias (dps): "
              << m_gyr_bias_dps.transpose() << ", std: " << stddev.transpose() << '\n';
    return true;
}
