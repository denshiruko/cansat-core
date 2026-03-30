#include "i2c_slave.h"

#include <cstring>

#include "esp_log.h"

I2CSlave::I2CSlave(I2CMaster* master, const uint8_t address, const char* tag): TAG(tag), master(master),
                                                                               device_handle(nullptr),
                                                                               address(address) {}

esp_err_t I2CSlave::init()
{
    if (!master)
    {
        ESP_LOGE(TAG, "I2CMaster instance is null");
        return ESP_ERR_INVALID_ARG;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = master->scl_speed_hz
    };

    if (const esp_err_t err = master->init_slave(device_config, device_handle); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize I2C slave device at address 0x%02x: %s", address, esp_err_to_name(err));
        device_handle = nullptr;
        return err;
    }
    ESP_LOGD(TAG, "I2C slave device 0x%02x initialized successfully with handle %p", address, device_handle);
    return ESP_OK;
}

esp_err_t I2CSlave::generic_write(const uint8_t* data, const uint32_t size, const int timeout_ms) const
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Attempt to write to an uninitialized I2C device 0x%02x", address);
        return ESP_ERR_INVALID_STATE;
    }
    return I2CMaster::write(device_handle, data, size, timeout_ms);
}

esp_err_t I2CSlave::generic_read(uint8_t* data, const uint32_t size, const int timeout_ms) const
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Attempt to read from an uninitialized I2C device 0x%02x", address);
        return ESP_ERR_INVALID_STATE;
    }
    return I2CMaster::read(device_handle, data, size, timeout_ms);
}

esp_err_t I2CSlave::generic_write_read(const uint8_t* write_data, const uint32_t write_size, uint8_t* read_data,
                                       const uint32_t read_size, const int timeout_ms) const
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Attempt to write/read from an uninitialized I2C device 0x%02x", address);
        return ESP_ERR_INVALID_STATE;
    }
    return I2CMaster::write_read(device_handle, write_data, write_size, read_data, read_size, timeout_ms);
}

esp_err_t I2CSlave::generic_write_register(const uint8_t reg, const uint8_t* data, const uint32_t size,
                                           const int timeout_ms) const
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Attempt to write to register of an uninitialized I2C device 0x%02x", address);
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t total_size = 1 + size;
    uint8_t buffer[total_size];
    buffer[0] = reg;
    memcpy(&buffer[1], data, size);
    if (const esp_err_t err = generic_write(buffer, total_size, timeout_ms); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to write data to register 0x%02x: %s", reg, esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Successfully wrote %lu bytes to register 0x%02x", size, reg);
    return ESP_OK;
}

esp_err_t I2CSlave::generic_read_register(const uint8_t reg, uint8_t* data, const uint32_t size,
                                          const int timeout_ms) const
{
    if (!device_handle)
    {
        ESP_LOGE(TAG, "Attempt to read from register of an uninitialized I2C device 0x%02x", address);
        return ESP_ERR_INVALID_STATE;
    }
    if (const esp_err_t err = generic_write_read(&reg, 1, data, size, timeout_ms); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to read from register 0x%02x: %s", reg, esp_err_to_name(err));
        return err;
    }
    ESP_LOGD(TAG, "Successfully read %lu bytes from register 0x%02x", size, reg);
    return ESP_OK;
}
