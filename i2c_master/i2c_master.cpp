#include "i2c_master.h"

#include "esp_log.h"

I2CMaster::I2CMaster(const i2c_master_bus_config_t& config, const uint32_t scl_speed_hz): scl_speed_hz(scl_speed_hz),
    bus_handle(nullptr), bus_config(config), bus_initialized(false) {}

I2CMaster::~I2CMaster()
{
    if (bus_initialized && bus_handle)
    {
        if (const esp_err_t err = i2c_del_master_bus(bus_handle); err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to delete I2C master bus: %s", esp_err_to_name(err));
        }
        else
        {
            ESP_LOGD(TAG, "I2C master bus deleted successfully");
        }
    }
}


esp_err_t I2CMaster::init_bus()
{
    if (bus_initialized)
    {
        ESP_LOGW(TAG, "I2C master bus is already initialized");
        return ESP_OK;
    }

    if (const esp_err_t err = i2c_new_master_bus(&bus_config, &bus_handle); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create I2C master bus: %s", esp_err_to_name(err));
        return err;
    }
    bus_initialized = true;
    ESP_LOGD(TAG, "I2C master bus initialized successfully");
    return ESP_OK;
}

esp_err_t I2CMaster::init_slave(const i2c_device_config_t& device_config, i2c_master_dev_handle_t& device_handle) const
{
    if (!bus_initialized || !bus_handle)
    {
        ESP_LOGE(TAG, "I2C master not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    if (const esp_err_t err = i2c_master_bus_add_device(bus_handle, &device_config, &device_handle); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add I2C device(0x%02x): %s", device_config.device_address, esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "I2C device(0x%02x) initialized successfully", device_config.device_address);
    return ESP_OK;
}

esp_err_t I2CMaster::write(i2c_master_dev_handle_t device_handle, const uint8_t* data, const uint32_t size,
                           const int timeout_ms)
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Invalid I2C device handle");
        return ESP_ERR_INVALID_ARG;
    }
    if (!data || size == 0)
    {
        ESP_LOGW(TAG, "No data to write or size is zero");
        return ESP_OK;
    }

    if (const esp_err_t err = i2c_master_transmit(device_handle, data, size, timeout_ms); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write data to I2C device: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t I2CMaster::read(i2c_master_dev_handle_t device_handle, uint8_t* data, const uint32_t size,
                          const int timeout_ms)
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Invalid I2C device handle");
        return ESP_ERR_INVALID_ARG;
    }
    if (!data || size == 0)
    {
        ESP_LOGW(TAG, "Size is zero");
        return ESP_OK;
    }

    if (const esp_err_t err = i2c_master_receive(device_handle, data, size, timeout_ms); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read data from I2C device: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t I2CMaster::write_read(i2c_master_dev_handle_t device_handle, const uint8_t* write_data,
                                const uint32_t write_size, uint8_t* read_data, const uint32_t read_size,
                                const int timeout_ms)
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Invalid I2C device handle");
        return ESP_ERR_INVALID_ARG;
    }
    if ((!write_data || write_size == 0) && (!read_data || read_size == 0))
    {
        ESP_LOGW(TAG, "No data to write/read or size is zero for both");
        return ESP_OK;
    }

    if (const esp_err_t err = i2c_master_transmit_receive(device_handle, write_data, write_size, read_data, read_size,
                                                          timeout_ms); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write/read data to/from I2C device: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}
