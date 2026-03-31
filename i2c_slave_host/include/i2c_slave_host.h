#pragma once
#include <functional>

#include "esp_err.h"
#include "driver/i2c_slave.h"
#include "freertos/FreeRTOS.h"

class I2CSlaveHost
{
public:
    I2CSlaveHost(gpio_num_t scl_io, gpio_num_t sda_io, uint8_t slave_addr, i2c_port_t i2c_port = I2C_NUM_0);
    ~I2CSlaveHost();

    esp_err_t begin(size_t register_map_size, size_t default_tx_size);
    void end();

    esp_err_t update_registers(uint8_t start_address, const uint8_t* data, size_t length);
    esp_err_t set_registers(uint8_t start_address, const uint8_t* data, size_t length) const;

    using on_read_request_callback_t = std::function<void(uint8_t address)>;
    void set_on_read_request_callback(on_read_request_callback_t callback);

private:
    enum class I2CSlaveEvent
    {
        RX_DONE,
        TX_REQUEST
    };

    [[noreturn]] void i2c_task();
    bool on_receive(const i2c_slave_rx_done_event_data_t* event_data);
    [[nodiscard]] bool on_request() const;

    static void i2c_task_trampoline(void* arg);
    static bool i2c_receive_cb_trampoline(i2c_slave_dev_handle_t handle,
                                          const i2c_slave_rx_done_event_data_t* event_data, void* arg);
    static bool i2c_request_cb_trampoline(i2c_slave_dev_handle_t handle,
                                          const i2c_slave_request_event_data_t* event_data, void* arg);

    const gpio_num_t m_scl_io;
    const gpio_num_t m_sda_io;
    const uint8_t m_slave_addr;
    const i2c_port_t m_i2c_port;

    i2c_slave_dev_handle_t m_handle = nullptr;
    QueueHandle_t m_event_queue = nullptr;

    uint8_t* m_registers[2] = {nullptr, nullptr};
    size_t m_reg_size = 0;
    size_t m_default_tx_size = 0;
    volatile int m_read_idx = 0;
    SemaphoreHandle_t m_reg_mutex = nullptr;

    bool m_is_running = false;
    TaskHandle_t m_task_handle = nullptr;
    SemaphoreHandle_t m_task_started_sem = nullptr;

    uint8_t m_current_address_ptr = 0;

    on_read_request_callback_t m_on_read_request_callback = nullptr;
};
