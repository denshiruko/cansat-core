#pragma once
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "hal/spi_types.h"
#include "soc/gpio_num.h"

/**
 * @struct SPIPins
 * @brief Structure to hold GPIO pins for SPI communication.
 */
struct SPIPins
{
    gpio_num_t MOSI;
    gpio_num_t MISO;
    gpio_num_t SCK;
    gpio_num_t CS;
};

/**
 * @class SDCard
 * @brief Class to handle operations related to an SD card using SPI.
 */
class SDCard
{
public:
    /**
     * @brief Constructor for the SDCard class.
     * @param pins The SPI pins used for communication.
     * @param host_id The SPI host ID.
     * @param mount_point The mount point for the SD card (default is "/sdcard").
     */
    SDCard(const SPIPins& pins, spi_host_device_t host_id, const char* mount_point = "/sdcard");

    /**
     * @brief Destructor for the SDCard class.
     * Cleans up the background task and queue.
     */
    ~SDCard();

    static constexpr auto TAG = "component:SDCard"; ///< Tag for logging.
    static constexpr uint16_t MAX_CHAR_SIZE = 2048; ///< Maximum character size for reading/writing files.
    static constexpr uint8_t MAX_FILENAME_SIZE = 64; ///< Maximum filename length.

    /**
     * @brief Initializes the SD card.
     * @return ESP_OK on success, or an error code on failure.
     */
    esp_err_t init();

    /**
     * @brief Asynchronously write data to a file on the SD card (Fire-and-Forget).
     * This function adds a write request to a queue and returns immediately.
     * The actual file writing is done in a background task.
     * @param filename The name of the file to open.
     * @param data The data to write to the file.
     * @return ESP_OK on success, ESP_ERR_INVALID_SIZE if data is too long, or ESP_FAIL if the queue is full.
     */
    esp_err_t write_file(const char* filename, const char* data) const;
    /**
     * @brief Asynchronously append data to a file on the SD card (Fire-and-Forget).
     * This function adds an append request to a queue and returns immediately.
     * The actual file writing is done in a background task.
     * @param filename The name of the file to open.
     * @param data The data to append to the file.
     * @return ESP_OK on success, ESP_ERR_INVALID_SIZE if data is too long, or ESP_FAIL if the queue is full.
     */
    esp_err_t append_file(const char* filename, const char* data) const;
    /**
     * @brief Read data from a file on the SD card. This operation is synchronous.
     * @param filename The name of the file to read.
     * @param buffer The buffer to store the read data.
     * @param buffer_size The size of the buffer, must be less than or equal to MAX_CHAR_SIZE.
     * @param line_number The line number to read from the file (default is 0, which reads the first line).
     * @return ESP_OK on success, ESP_ERR_INVALID_SIZE if the buffer_size exceeds MAX_CHAR_SIZE, or an error code on failure.
     */
    esp_err_t read_file(const char* filename, char* buffer, uint8_t buffer_size, unsigned int line_number = 0) const;

private:
    /**
     * @brief Private structure to hold information for a write request.
     */
    struct WriteRequest
    {
        char filename[MAX_FILENAME_SIZE];
        char data[MAX_CHAR_SIZE + 1];
        char mode[2]; // "w" or "a"
    };

    /**
     * @brief Opens a file with the given mode.
     * @param filename The name of the file to open.
     * @param mode The mode in which to open the file (e.g., "r", "w").
     * @param file Reference to the FILE pointer that will be set to the opened file.
     * @return ESP_OK on success, ESP_FAIL if the file cannot be opened.
     */
    esp_err_t open_file(const char* filename, const char* mode, FILE*& file) const;

    /**
     * @brief Performs the actual synchronous file write/append operation.
     * This is called by the background task.
     * @param filename The name of the file.
     * @param data The data to write.
     * @param mode The file open mode ("w" or "a").
     * @return ESP_OK on success, or an error code on failure.
     */
    esp_err_t perform_write(const char* filename, const char* data, const char* mode) const;

    /**
     * @brief The background task that processes write requests from the queue.
     * @param pvParameters A pointer to the SDCard instance.
     */
    static void sd_writer_task(void* pvParameters);

    SPIPins pins; ///< SPI pins used for communication.
    spi_host_device_t host_id; ///< SPI host ID.
    const char* mount_point; ///< Mount point for the SD card.
    uint8_t mount_point_path_length;
    ///< Length of the mount point path. uint8_t because exFAT supports paths up to 255 characters.

    QueueHandle_t write_queue; ///< Queue for pending write requests.
    TaskHandle_t writer_task_handle; ///< Handle for the writer task.
};
