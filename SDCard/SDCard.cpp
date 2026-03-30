#include "SDCard.h"

#include <cstring>

#include "esp_vfs_fat.h"

SDCard::SDCard(const SPIPins& pins, const spi_host_device_t host_id, const char* mount_point) : pins(pins),
    host_id(host_id), mount_point(mount_point), mount_point_path_length(strlen(mount_point)),
    write_queue(nullptr), writer_task_handle(nullptr) {}

SDCard::~SDCard()
{
    if (writer_task_handle != nullptr)
    {
        vTaskDelete(writer_task_handle);
        writer_task_handle = nullptr;
    }
    if (write_queue != nullptr)
    {
        vQueueDelete(write_queue);
        write_queue = nullptr;
    }
    if (const esp_err_t err = esp_vfs_fat_sdcard_unmount(mount_point, nullptr); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to unmount SD card: %s", esp_err_to_name(err));
    }
    if (const esp_err_t err = spi_bus_free(host_id); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to free SPI bus: %s", esp_err_to_name(err));
        return;
    }
    if (const esp_err_t err = spi_bus_free(host_id); err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to free SPI bus: %s", esp_err_to_name(err));
    }
    ESP_LOGI(TAG, "SD card unmounted");
}


esp_err_t SDCard::init()
{
    constexpr esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    sdmmc_card_t* card;

    constexpr sdmmc_host_t host = SDSPI_HOST_DEFAULT();

    const spi_bus_config_t bus_cfg = {
        .mosi_io_num = pins.MOSI,
        .miso_io_num = pins.MISO,
        .sclk_io_num = pins.SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    if (const esp_err_t ret = spi_bus_initialize(host_id, &bus_cfg, SDSPI_DEFAULT_DMA); ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize SPI bus");
        return ret;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = pins.CS;
    slot_config.host_id = host_id;

    if (const esp_err_t err = esp_vfs_fat_sdspi_mount(mount_point, &host, &slot_config, &mount_config, &card);
        err != ESP_OK)
    {
        if (err == ESP_FAIL)
        {
            ESP_LOGE(
                TAG, "Failed to mount filesystem. If you want to format the card, set format_if_mount_failed to true.");
        }
        else
        {
            ESP_LOGE(
                TAG, "Failed to initialize the card (%s). Make sure SD card lines have pull-up resistors in place.",
                esp_err_to_name(err));
        }
        return err;
    }

    write_queue = xQueueCreate(100, sizeof(WriteRequest));
    if (write_queue == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create write queue");
        return ESP_FAIL;
    }
    if (xTaskCreate(sd_writer_task, "sd_writer", 8192, this, 5, &writer_task_handle) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create writer task.");
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t SDCard::write_file(const char* filename, const char* data) const
{
    if (strlen(data) > MAX_CHAR_SIZE)
    {
        ESP_LOGE(TAG, "Data exceeds maximum allowed size.");
        return ESP_ERR_INVALID_SIZE;
    }
    if (strlen(filename) > MAX_FILENAME_SIZE)
    {
        ESP_LOGE(TAG, "Filename exceeds maximum allowed size.");
        return ESP_ERR_INVALID_SIZE;
    }
    WriteRequest request{};
    strncpy(request.filename, filename, MAX_FILENAME_SIZE);
    strncpy(request.data, data, MAX_CHAR_SIZE + 1);
    strncpy(request.mode, "w", 2);

    if (xQueueSend(write_queue, &request, 0) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to send write request to queue. Queue might be full.");
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t SDCard::append_file(const char* filename, const char* data) const
{
    if (strlen(data) > MAX_CHAR_SIZE)
    {
        ESP_LOGE(TAG, "Data exceeds maximum allowed size.");
        return ESP_ERR_INVALID_SIZE;
    }
    if (strlen(filename) > MAX_FILENAME_SIZE)
    {
        ESP_LOGE(TAG, "Filename exceeds maximum allowed size.");
        return ESP_ERR_INVALID_SIZE;
    }
    WriteRequest request{};
    strncpy(request.filename, filename, MAX_FILENAME_SIZE);
    strncpy(request.data, data, MAX_CHAR_SIZE + 1);
    strncpy(request.mode, "a", 2);

    if (xQueueSend(write_queue, &request, 0) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to send append request to queue. Queue might be full.");
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t SDCard::read_file(const char* filename, char* buffer, const uint8_t buffer_size,
                            const unsigned int line_number) const
{
    if (buffer_size > MAX_CHAR_SIZE)
    {
        ESP_LOGE(TAG, "Buffer size exceeds maximum allowed size.");
        return ESP_ERR_INVALID_SIZE;
    }
    FILE* f;
    if (const esp_err_t err = open_file(filename, "r", f); err != ESP_OK)
    {
        return err;
    }

    char line[buffer_size];
    unsigned int current_line = 0;
    bool found = false;
    while (fgets(line, sizeof(line), f) != nullptr)
    {
        if (current_line == line_number)
        {
            strncpy(buffer, line, buffer_size);
            found = true;
            break;
        }
        current_line++;
    }
    fclose(f);

    if (found)
    {
        ESP_LOGI(TAG, "Read from file '%s'", buffer);
        return ESP_OK;
    }
    buffer[0] = '\0';
    ESP_LOGW(TAG, "Line %u not found in file '%s'", line_number, filename);
    return ESP_ERR_NOT_FOUND;
}

esp_err_t SDCard::open_file(const char* filename, const char* mode, FILE*& file) const
{
    const size_t file_path_size = mount_point_path_length + strlen(filename) + 2; // +2 for '/' and '\0'
    char file_path[file_path_size];
    snprintf(file_path, file_path_size, "%s/%s", mount_point, filename);
    file = fopen(file_path, mode);
    if (file == nullptr)
    {
        ESP_LOGE(TAG, "Failed to open file: %s in mode '%s'", file_path, mode);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Opened file: %s in mode '%s'", file_path, mode);
    return ESP_OK;
}

esp_err_t SDCard::perform_write(const char* filename, const char* data, const char* mode) const
{
    FILE* f;
    if (const esp_err_t err = open_file(filename, mode, f); err != ESP_OK)
    {
        return err; // Error already logged in open_file
    }

    if (fprintf(f, "%s", data) < 0)
    {
        ESP_LOGE(TAG, "fprintf failed to write to %s", filename);
        fclose(f);
        return ESP_FAIL;
    }

    fclose(f);
    ESP_LOGI(TAG, "Successfully wrote to %s", filename);
    return ESP_OK;
}

void SDCard::sd_writer_task(void* pvParameters)
{
    // The parameter is a pointer to the SDCard instance.
    const auto* self = static_cast<SDCard*>(pvParameters);
    WriteRequest request{};

    ESP_LOGI(TAG, "Writer task started.");

    while (true)
    {
        // Wait indefinitely for a request to appear in the queue.
        if (xQueueReceive(self->write_queue, &request, portMAX_DELAY) == pdPASS)
        {
            ESP_LOGI(TAG, "Writer task received request for file: %s", request.filename);
            // ReSharper disable once CppExpressionWithoutSideEffects
            self->perform_write(request.filename, request.data, request.mode);
        }
    }
}
