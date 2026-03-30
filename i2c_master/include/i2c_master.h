#pragma once
#include "driver/i2c_master.h"

/**
 * @class I2CMaster
 * @brief Class for controlling I2C master communication.
 *
 * This class provides methods to initialize the I2C master bus, add I2C slave devices,
 * and perform read/write operations.
 */
class I2CMaster
{
public:
    /**
     * @brief Constructor for I2CMaster.
     * @param config Configuration settings for the I2C master bus.
     * @param scl_speed_hz Speed of the SCL line in Hz (default is 400000:400k).
     */
    explicit I2CMaster(const i2c_master_bus_config_t& config, uint32_t scl_speed_hz = 400000);

    /**
     * @brief Destructor for I2CMaster.
     *
     * This destructor deletes the I2C master bus if it has been initialized.
     */
    ~I2CMaster();

    static constexpr auto TAG = "component:i2c_master"; // Tag for logging.

    /**
     * @brief Initializes the I2C master bus.
     *
     * @return ESP_OK on success, or an error code on failure.
     */
    esp_err_t init_bus();

    /**
     * @brief Initializes an I2C slave device.
     *
     * @param device_config Configuration settings for the I2C slave device.
     * @param device_handle Pointer to store the handle of the I2C device.
     * @return ESP_OK on success, or an error code on failure.
     */
    esp_err_t init_slave(const i2c_device_config_t& device_config, i2c_master_dev_handle_t& device_handle) const;

    /**
     * @brief Writes data to an I2C slave device.
     *
     * @param device_handle Handle to the I2C device.
     * @param data Pointer to the data to be written.
     * @param size Size of the data to be written.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, or an error code on failure.
     */
    static esp_err_t write(i2c_master_dev_handle_t device_handle, const uint8_t* data, uint32_t size, int timeout_ms);

    /**
     * @brief Reads data from an I2C device.
     *
     * @param device_handle Handle to the I2C device.
     * @param data Pointer to store the data read from the device.
     * @param size Size of the data to be read.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, or an error code on failure.
     */
    static esp_err_t read(i2c_master_dev_handle_t device_handle, uint8_t* data, uint32_t size, int timeout_ms);

    /**
     * @brief Writes data to and reads data from an I2C device.
     *
     * @param device_handle Handle of the I2C device.
     * @param write_data Pointer to the data to be written.
     * @param write_size Size of the data to be written.
     * @param read_data Pointer to store the data read from the device.
     * @param read_size Size of the data to be read.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, error code on failure.
     */
    static esp_err_t write_read(i2c_master_dev_handle_t device_handle, const uint8_t* write_data, uint32_t write_size,
                                uint8_t* read_data, uint32_t read_size, int timeout_ms);

    const uint32_t scl_speed_hz; // Speed of the SCL line in Hz.

private:
    i2c_master_bus_handle_t bus_handle; // Handle for the I2C master bus.
    i2c_master_bus_config_t bus_config; // Configuration settings for the I2C master bus.
    bool bus_initialized; // Flag indicating if the I2C master bus has been initialized.
};
