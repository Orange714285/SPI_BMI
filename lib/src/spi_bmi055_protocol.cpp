#include "spi_bmi055_protocol.hpp"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>

bool SPI_BMI055_Protocol::spi_init()
{
    // V1.0: MPU nCS -> CS_GYRO -> BCM GPIO7, i.e. SPI0 CE1.
    m_fd_imu = open("/dev/spidev0.1", O_RDWR);
    if (m_fd_imu < 0) {
        std::cerr << "[ERROR] open /dev/spidev0.1: " << std::strerror(errno) << '\n';
        return false;
    }
    uint8_t mode = SPI_MODE_0, bits = 8;
    if (ioctl(m_fd_imu, SPI_IOC_WR_MODE, &mode) < 0
        || ioctl(m_fd_imu, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0
        || ioctl(m_fd_imu, SPI_IOC_WR_MAX_SPEED_HZ, &m_spi_speed) < 0) {
        std::cerr << "[ERROR] configure MPU-6500 SPI: " << std::strerror(errno) << '\n';
        return false;
    }
    m_chip = gpiod_chip_open("/dev/gpiochip0");
    m_line_settings = gpiod_line_settings_new();
    m_line_config = gpiod_line_config_new();
    if (!m_chip || !m_line_settings || !m_line_config) return false;
    if (gpiod_line_settings_set_direction(m_line_settings, GPIOD_LINE_DIRECTION_INPUT) < 0
        || gpiod_line_settings_set_bias(m_line_settings, GPIOD_LINE_BIAS_PULL_DOWN) < 0
        || gpiod_line_settings_set_edge_detection(m_line_settings, GPIOD_LINE_EDGE_RISING) < 0)
        return false;
    const unsigned offsets[] = {m_GPIO_INT_IMU};
    if (gpiod_line_config_add_line_settings(m_line_config, offsets, 1, m_line_settings) < 0)
        return false;
    m_line_request = gpiod_chip_request_lines(m_chip, nullptr, m_line_config);
    m_event_buffer = gpiod_edge_event_buffer_new(64);
    if (!m_line_request || !m_event_buffer) {
        std::cerr << "[ERROR] request GPIO15 MPU-6500 DRDY\n";
        return false;
    }
    return true;
}

bool SPI_BMI055_Protocol::wait_and_drain_edge_events(int64_t timeout_ns)
{
    if (!m_line_request || !m_event_buffer) return false;
    int pending = gpiod_line_request_wait_edge_events(m_line_request, timeout_ns);
    if (pending <= 0) {
        std::cerr << (pending == 0 ? "[WARNING] MPU-6500 DRDY timeout\n"
                                  : "[ERROR] wait MPU-6500 DRDY\n");
        return false;
    }
    do {
        if (gpiod_line_request_read_edge_events(m_line_request, m_event_buffer, 64) <= 0)
            return false;
        pending = gpiod_line_request_wait_edge_events(m_line_request, 0);
    } while (pending == 1);
    return pending >= 0;
}

bool SPI_BMI055_Protocol::wait_for_acc_drdy(int64_t ns) { return wait_and_drain_edge_events(ns); }
bool SPI_BMI055_Protocol::wait_for_gyr_drdy(int64_t ns) { return wait_and_drain_edge_events(ns); }

bool SPI_BMI055_Protocol::spi_accel_start() {
    m_active_device = Device::ACCEL; m_tx_buf.clear(); m_rx_ptrs.clear(); return true;
}
bool SPI_BMI055_Protocol::spi_gyro_start() {
    m_active_device = Device::GYRO; m_tx_buf.clear(); m_rx_ptrs.clear(); return true;
}
bool SPI_BMI055_Protocol::spi_swap_byte(uint8_t tx, uint8_t& rx) {
    m_tx_buf.push_back(tx); m_rx_ptrs.push_back(&rx); return true;
}
bool SPI_BMI055_Protocol::spi_swap_byte(uint8_t tx) {
    m_tx_buf.push_back(tx); m_rx_ptrs.push_back(nullptr); return true;
}
bool SPI_BMI055_Protocol::spi_stop()
{
    if (m_active_device == Device::NONE || m_tx_buf.empty()) return false;
    std::vector<uint8_t> rx(m_tx_buf.size());
    spi_ioc_transfer tr{};
    tr.tx_buf = reinterpret_cast<unsigned long>(m_tx_buf.data());
    tr.rx_buf = reinterpret_cast<unsigned long>(rx.data());
    tr.len = static_cast<uint32_t>(m_tx_buf.size());
    // Datasheet permits 20 MHz only for sensor/interrupt-register reads; all
    // configuration and identity accesses remain at the guaranteed 1 MHz.
    const uint8_t reg = m_tx_buf.front() & 0x7F;
    const bool fast_sensor_read = (m_tx_buf.front() & 0x80) != 0
        && reg >= 0x3A && reg <= 0x60;
    tr.speed_hz = fast_sensor_read ? 20000000U : m_spi_speed;
    tr.bits_per_word = 8;
    const bool ok = m_fd_imu >= 0 && ioctl(m_fd_imu, SPI_IOC_MESSAGE(1), &tr) >= 0;
    if (ok) {
        for (std::size_t i = 0; i < rx.size(); ++i) if (m_rx_ptrs[i]) *m_rx_ptrs[i] = rx[i];
    } else {
        std::cerr << "[ERROR] MPU-6500 SPI transaction: " << std::strerror(errno) << '\n';
    }
    m_active_device = Device::NONE; m_tx_buf.clear(); m_rx_ptrs.clear();
    return ok;
}

bool SPI_BMI055_Protocol::spi_write_cs_gyro(int) { return true; }
bool SPI_BMI055_Protocol::spi_write_cs_accel(int) { return true; }
int SPI_BMI055_Protocol::spi_read_spi_miso() { return 0; }
bool SPI_BMI055_Protocol::spi_write_spi_mosi(int) { return true; }
bool SPI_BMI055_Protocol::spi_write_spi_clk(int) { return true; }

SPI_BMI055_Protocol::~SPI_BMI055_Protocol()
{
    if (m_event_buffer) gpiod_edge_event_buffer_free(m_event_buffer);
    if (m_line_request) gpiod_line_request_release(m_line_request);
    if (m_line_config) gpiod_line_config_free(m_line_config);
    if (m_line_settings) gpiod_line_settings_free(m_line_settings);
    if (m_chip) gpiod_chip_close(m_chip);
    if (m_fd_imu >= 0) close(m_fd_imu);
}
