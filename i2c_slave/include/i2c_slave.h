#pragma once
#include "i2c_master.h"

/**
 * @class I2CSlave
 * @brief Class for controlling I2C slave communication.
 *
 * This class provides methods to initialize the I2C slave device, perform read/write
 * operations, and defines a pure virtual method for reading chip-specific data.
 */
class I2CSlave
{
public:
    /**
     * @brief Constructor for the I2CSlave class.
     *
     * @param master Pointer to the I2CMaster instance.
     * @param address I2C address of the slave device.
     * @param tag Tag for logging.
     */
    explicit I2CSlave(I2CMaster* master, uint8_t address, const char* tag);

    /**
     * @brief Destructor for the I2CSlave class.
     *
     * This destructor is virtual and defaulted.
     */
    virtual ~I2CSlave() = default;

    const char* TAG; // Tag for logging.
    /**
     * @brief Initializes the I2C slave device.
     *
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t init();

    /**
     * @brief Writes data to the I2C slave device.
     *
     * @param data Pointer to the data to be written.
     * @param size Size of the data to be written.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t generic_write(const uint8_t* data, uint32_t size, int timeout_ms) const;

    /**
     * @brief Reads data from the I2C slave device.
     *
     * @param data Pointer to store the data read from the device.
     * @param size Size of the data to be read.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t generic_read(uint8_t* data, uint32_t size, int timeout_ms) const;

    /**
     * @brief Writes data to and reads data from the I2C slave device.
     *
     * @param write_data Pointer to the data to be written.
     * @param write_size Size of the data to be written.
     * @param read_data Pointer to store the data read from the device.
     * @param read_size Size of the data to be read.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t generic_write_read(const uint8_t* write_data, uint32_t write_size, uint8_t* read_data, uint32_t read_size,
                                 int timeout_ms) const;

    /**
     * @brief Writes data to a specific register of the I2C slave device.
     *
     * @param reg Register address to write to.
     * @param data Pointer to the data to be written.
     * @param size Size of the data to be written.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t generic_write_register(uint8_t reg, const uint8_t* data, uint32_t size, int timeout_ms) const;

    /**
     * @brief Reads data from a specific register of the I2C slave device.
     *
     * @param reg Register address to read from.
     * @param data Pointer to store the data read from the device.
     * @param size Size of the data to be read.
     * @param timeout_ms Timeout in milliseconds.
     * @return ESP_OK on success, error code on failure.
     */
    esp_err_t generic_read_register(uint8_t reg, uint8_t* data, uint32_t size, int timeout_ms) const;

    /**
     * @brief Pure virtual method to read chip-specific data.
     *
     * This method must be implemented by derived classes.
     *
     * @return ESP_OK on success, error code on failure.
     */
    virtual esp_err_t read_chip_data() = 0;

protected:
    I2CMaster* master; // Pointer to the I2CMaster instance.
    i2c_master_dev_handle_t device_handle; // Handle for the I2C slave device.
    uint8_t address; // I2C address of the slave device.
};
