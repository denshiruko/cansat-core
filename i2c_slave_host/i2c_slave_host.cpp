#include "i2c_slave_host.h"

#include <cstring>
#include <new>
#include <utility>

#include "esp_log.h"

static constexpr auto* TAG = "I2CSlaveHost";

I2CSlaveHost::I2CSlaveHost(const gpio_num_t scl_io, const gpio_num_t sda_io, const uint8_t slave_addr,
                           const i2c_port_t i2c_port)
    : m_scl_io(scl_io), m_sda_io(sda_io), m_slave_addr(slave_addr), m_i2c_port(i2c_port) {}

I2CSlaveHost::~I2CSlaveHost()
{
    end();
}

esp_err_t I2CSlaveHost::begin(const size_t register_map_size, const size_t default_tx_size)
{
    if (m_is_running)
    {
        ESP_LOGW(TAG, "I2C Slave Host is already running.");
        return ESP_ERR_INVALID_STATE;
    }

    m_registers[0] = new(std::nothrow) uint8_t[register_map_size];
    m_registers[1] = new(std::nothrow) uint8_t[register_map_size];
    if (!m_registers[0] || !m_registers[1])
    {
        ESP_LOGE(TAG, "Failed to allocate memory for register maps.");
        end();
        return ESP_ERR_NO_MEM;
    }
    m_reg_size = register_map_size;
    m_default_tx_size = default_tx_size;
    memset(m_registers[0], 0, m_reg_size);
    memset(m_registers[1], 0, m_reg_size);

    m_reg_mutex = xSemaphoreCreateMutex();
    if (!m_reg_mutex)
    {
        ESP_LOGE(TAG, "Failed to create mutex.");
        end();
        return ESP_FAIL;
    }

    m_event_queue = xQueueCreate(10, sizeof(I2CSlaveEvent));
    if (!m_event_queue)
    {
        ESP_LOGE(TAG, "Failed to create event queue.");
        end();
        return ESP_FAIL;
    }

    i2c_slave_config_t i2c_slv_config = {};
    i2c_slv_config.i2c_port = m_i2c_port;
    i2c_slv_config.scl_io_num = m_scl_io;
    i2c_slv_config.sda_io_num = m_sda_io;
    i2c_slv_config.slave_addr = m_slave_addr;
    i2c_slv_config.send_buf_depth = 256;
    i2c_slv_config.receive_buf_depth = 256;
    i2c_slv_config.clk_source = I2C_CLK_SRC_DEFAULT;

    esp_err_t ret = i2c_new_slave_device(&i2c_slv_config, &m_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create I2C slave device: %s", esp_err_to_name(ret));
        end();
        return ret;
    }

    constexpr i2c_slave_event_callbacks_t cbs = {
        .on_request = i2c_request_cb_trampoline,
        .on_receive = i2c_receive_cb_trampoline,
    };
    ret = i2c_slave_register_event_callbacks(m_handle, &cbs, this);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register callbacks: %s", esp_err_to_name(ret));
        end();
        return ret;
    }

    m_task_started_sem = xSemaphoreCreateBinary();
    if (m_task_started_sem == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create task started semaphore");
        end();
        return ESP_FAIL;
    }

    if (xTaskCreate(i2c_task_trampoline, "i2c_slave_task", 4096, this, 10, &m_task_handle) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create I2C task");
        end();
        return ESP_FAIL;
    }

    m_is_running = true;
    xSemaphoreGive(m_task_started_sem);
    ESP_LOGI(TAG, "I2C Slave Host started on address 0x%02X with %zu bytes register map.", m_slave_addr, m_reg_size);
    return ESP_OK;
}

void I2CSlaveHost::end()
{
    m_is_running = false;
    vTaskDelay(pdMS_TO_TICKS(50));
    if (m_task_handle)
    {
        vTaskDelete(m_task_handle);
        m_task_handle = nullptr;
    }
    if (m_handle)
    {
        i2c_del_slave_device(m_handle);
        m_handle = nullptr;
    }
    if (m_event_queue)
    {
        vQueueDelete(m_event_queue);
        m_event_queue = nullptr;
    }
    if (m_reg_mutex)
    {
        vSemaphoreDelete(m_reg_mutex);
        m_reg_mutex = nullptr;
    }
    if (m_registers[0])
    {
        delete[] m_registers[0];
        m_registers[0] = nullptr;
    }
    if (m_registers[1])
    {
        delete[] m_registers[1];
        m_registers[1] = nullptr;
    }
    m_reg_size = 0;
    ESP_LOGI(TAG, "I2C Slave Host stopped.");
}

esp_err_t I2CSlaveHost::update_registers(const uint8_t start_address, const uint8_t* data, const size_t length)
{
    if (!m_is_running) return ESP_ERR_INVALID_STATE;
    if (start_address + length > m_reg_size) return ESP_ERR_INVALID_ARG;

    if (xSemaphoreTake(m_reg_mutex, portMAX_DELAY) == pdTRUE)
    {
        const int write_idx = 1 - m_read_idx;
        memcpy(&m_registers[write_idx][start_address], data, length);
        m_read_idx = write_idx;
        xSemaphoreGive(m_reg_mutex);
        return ESP_OK;
    }
    return ESP_FAIL;
}

esp_err_t I2CSlaveHost::set_registers(const uint8_t start_address, const uint8_t* data,
                                      const size_t length) const
{
    if (!m_is_running) return ESP_ERR_INVALID_STATE;
    if (start_address + length > m_reg_size) return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(m_reg_mutex, portMAX_DELAY) == pdTRUE)
    {
        memcpy(&m_registers[m_read_idx][start_address], data, length);
        xSemaphoreGive(m_reg_mutex);
        return ESP_OK;
    }
    return ESP_FAIL;
}


void I2CSlaveHost::set_on_read_request_callback(on_read_request_callback_t callback)
{
    m_on_read_request_callback = std::move(callback);
}


bool I2CSlaveHost::on_receive(const i2c_slave_rx_done_event_data_t* event_data)
{
    if (event_data->length > 0)
    {
        m_current_address_ptr = event_data->buffer[0];
    }
    constexpr auto evt = I2CSlaveEvent::RX_DONE;
    BaseType_t task_woken = pdFALSE;
    xQueueSendFromISR(m_event_queue, &evt, &task_woken);
    return task_woken == pdTRUE;
}

bool I2CSlaveHost::on_request() const
{
    constexpr auto evt = I2CSlaveEvent::TX_REQUEST;
    BaseType_t task_woken = pdFALSE;
    xQueueSendFromISR(m_event_queue, &evt, &task_woken);
    return task_woken == pdTRUE;
}

[[noreturn]] void I2CSlaveHost::i2c_task()
{
    I2CSlaveEvent event;
    auto* temp_tx_buffer = new(std::nothrow) uint8_t[m_reg_size];
    if (!temp_tx_buffer)
    {
        ESP_LOGE(TAG, "Failed to allocate temporary TX buffer.");
        m_is_running = false;
        if (m_task_started_sem)
            xSemaphoreGive(m_task_started_sem);
        vTaskDelete(nullptr);
    }

    if (xSemaphoreTake(m_task_started_sem, portMAX_DELAY) != pdTRUE)
    {
        ESP_LOGE(TAG, "Failed to take task started semaphore.");
    }
    vSemaphoreDelete(m_task_started_sem);
    m_task_started_sem = nullptr;

    while (true)
    {
        if (xQueueReceive(m_event_queue, &event, pdMS_TO_TICKS(10)) == pdTRUE)
        {
            if (event == I2CSlaveEvent::RX_DONE)
            {
                ESP_LOGD(TAG, "RX_DONE: Master set address pointer to 0x%02X. Preloading TX FIFO.",
                         m_current_address_ptr);

                if (xSemaphoreTake(m_reg_mutex, pdMS_TO_TICKS(50)) == pdTRUE)
                {
                    memcpy(temp_tx_buffer, m_registers[m_read_idx], m_reg_size);
                    xSemaphoreGive(m_reg_mutex);
                }
                else
                {
                    ESP_LOGE(TAG, "RX_DONE: Failed to take mutex to create snapshot.");
                    continue;
                }

                if (m_current_address_ptr < m_reg_size)
                {
                    size_t data_to_send_len;
                    if (m_default_tx_size > 0)
                    {
                        data_to_send_len = m_default_tx_size;
                        if (m_current_address_ptr + data_to_send_len > m_reg_size)
                        {
                            data_to_send_len = m_reg_size - m_current_address_ptr;
                        }
                    }
                    else
                    {
                        data_to_send_len = m_reg_size - m_current_address_ptr;
                    }

                    if (data_to_send_len > 0)
                    {
                        uint32_t written_len = 0;
                        const esp_err_t err = i2c_slave_write(m_handle, &temp_tx_buffer[m_current_address_ptr],
                                                              data_to_send_len, &written_len, pdMS_TO_TICKS(50));

                        if (err != ESP_OK || written_len == 0)
                        {
                            ESP_LOGE(TAG, "Failed to preload TX FIFO: %s, written: %lu", esp_err_to_name(err),
                                     written_len);
                        }
                    }
                }
            }
            else if (event == I2CSlaveEvent::TX_REQUEST)
            {
                ESP_LOGD(TAG, "TX_REQUEST: Master is reading from the preloaded FIFO.");
                if (m_on_read_request_callback)
                {
                    m_on_read_request_callback(m_current_address_ptr);
                }
            }
        }
    }
}

void I2CSlaveHost::i2c_task_trampoline(void* arg) { static_cast<I2CSlaveHost*>(arg)->i2c_task(); }

bool I2CSlaveHost::i2c_receive_cb_trampoline(i2c_slave_dev_handle_t handle,
                                             const i2c_slave_rx_done_event_data_t* event_data, void* arg)
{
    return static_cast<I2CSlaveHost*>(arg)->on_receive(event_data);
}

bool I2CSlaveHost::i2c_request_cb_trampoline(i2c_slave_dev_handle_t handle,
                                             const i2c_slave_request_event_data_t* event_data, void* arg)
{
    return static_cast<I2CSlaveHost*>(arg)->on_request();
}
