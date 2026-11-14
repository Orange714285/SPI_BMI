#pragma once
#include <cstdint>
#include <vector>
#include <gpiod.h>

// Name retained to keep the existing IMU architecture stable.  PCB V1.0 uses
// one MPU-6500 for both logical channels, on SPI0 CE1 with one DRDY signal.
class SPI_BMI055_Protocol {
    int m_fd_imu = -1;
    uint32_t m_spi_speed = 1000000; // safe for every MPU-6500 register
    enum class Device { NONE, ACCEL, GYRO };
    Device m_active_device = Device::NONE;
    std::vector<uint8_t> m_tx_buf;
    std::vector<uint8_t*> m_rx_ptrs;
    struct gpiod_chip* m_chip = nullptr;
    struct gpiod_line_settings* m_line_settings = nullptr;
    struct gpiod_line_config* m_line_config = nullptr;
    struct gpiod_line_request* m_line_request = nullptr;
    struct gpiod_edge_event_buffer* m_event_buffer = nullptr;
    static constexpr unsigned m_GPIO_INT_IMU = 15;
    bool wait_and_drain_edge_events(int64_t timeout_ns);
public:
    SPI_BMI055_Protocol() = default;
    ~SPI_BMI055_Protocol();
    bool spi_init();
    bool wait_for_acc_drdy(int64_t timeout_ns);
    bool wait_for_gyr_drdy(int64_t timeout_ns);
    bool spi_write_cs_gyro(int);
    bool spi_write_cs_accel(int);
    int spi_read_spi_miso();
    bool spi_write_spi_mosi(int);
    bool spi_write_spi_clk(int);
    bool spi_accel_start();
    bool spi_gyro_start();
    bool spi_stop();
    bool spi_swap_byte(uint8_t tx, uint8_t& rx);
    bool spi_swap_byte(uint8_t tx);
};
