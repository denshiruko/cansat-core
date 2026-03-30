#include "IM920sL.h"

#include <cstring>

#include "esp_log.h"

IM920sL::IM920sL(const uart_port_t uart_num, const gpio_num_t tx_pin, const gpio_num_t rx_pin):
    uart_num(uart_num), tx_pin(tx_pin), rx_pin(rx_pin), command_queue(nullptr), uart_task_handle(nullptr),
    command_processor_task_handle(nullptr), response_map_mutex(nullptr), command_lock(nullptr),
    response_buffer_mutex(nullptr), is_initialized(false) {}

IM920sL::~IM920sL()
{
    if (is_initialized)
    {
        vTaskDelete(command_processor_task_handle);
        vTaskDelete(uart_task_handle);
        uart_driver_delete(uart_num);
        vSemaphoreDelete(response_map_mutex);
        vSemaphoreDelete(command_lock);
        vSemaphoreDelete(response_buffer_mutex);
        vQueueDelete(command_queue);
        is_initialized = false;
    }
}

esp_err_t IM920sL::init()
{
    constexpr uart_config_t uart2_config = {
        .baud_rate = 19200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    if (const esp_err_t err = uart_driver_install(uart_num, RX_BUF_SIZE * 2, 0, 0, nullptr,
                                                  0); err != ESP_OK)
    {
        ESP_LOGE(TAG, "uart_driver_install failed with error: %s (0x%x)", esp_err_to_name(err), err);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "UART driver installed.");
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart2_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    command_queue = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(CommandRequest));
    response_map_mutex = xSemaphoreCreateMutex();
    command_lock = xSemaphoreCreateBinary();
    response_buffer_mutex = xSemaphoreCreateMutex();
    xSemaphoreGive(command_lock);
    if (command_queue == nullptr || response_map_mutex == nullptr || command_lock == nullptr ||
        response_buffer_mutex == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create synchronization primitives.");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Sync objects created.");
    xTaskCreate(uart_event_task_static, "uart_event_task", 8192, this, 12, &uart_task_handle);
    xTaskCreate(command_processor_task_static, "cmd_proc_task", 8192, this, 10, &command_processor_task_handle);

    is_initialized = true;
    ESP_LOGI(TAG, "UART2 initialized successfully.");
    return ESP_OK;
}

uint32_t IM920sL::reset_module_async()
{
    return send_command_async("SRST", CommandPriority::URGENT);
}

void IM920sL::set_data_received_callback(DataReceivedCallback callback)
{
    data_received_callback = std::move(callback);
}


uint32_t IM920sL::send_command_async(const std::string& command, const CommandPriority priority, const TickType_t ttl,
                                     const TickType_t response_timeout)
{
    if (!is_initialized)
    {
        ESP_LOGE(TAG, "IM920sL is not initialized. Cannot send command.");
        return 0;
    }

    CommandRequest request = {};
    request.id = generate_command_id();
    if (request.id == 0)
    {
        request.id = generate_command_id();
    }
    request.priority = priority;
    request.issue_time = xTaskGetTickCount();
    request.ttl = ttl;
    request.response_timeout = response_timeout;
    strncpy(request.command, command.c_str(), MAX_COMMAND_LEN - 1);
    request.command[MAX_COMMAND_LEN - 1] = '\0';
    ESP_LOGD(TAG, "Queuing command ID %lu: %s", request.id, request.command);
    const BaseType_t result = priority >= CommandPriority::HIGH
                                  ? xQueueSendToFront(command_queue, &request, portMAX_DELAY)
                                  : xQueueSend(command_queue, &request, portMAX_DELAY);
    if (result != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to send command to queue: %s", command.c_str());
        return 0;
    }
    store_response(request.id, CommandStatus::PENDING, "");
    return request.id;
}

IM920sL::CommandStatus IM920sL::get_command_response(const uint32_t command_id, char* response_buffer,
                                                     const size_t buffer_size)
{
    if (xSemaphoreTake(response_map_mutex, portMAX_DELAY) == pdTRUE)
    {
        if (const auto it = response_map.find(command_id); it != response_map.end())
        {
            const auto [status, response_str] = it->second;
            if (status != CommandStatus::PENDING)
            {
                if (response_buffer != nullptr && buffer_size > 0)
                {
                    strncpy(response_buffer, response_str.c_str(), buffer_size - 1);
                    response_buffer[buffer_size - 1] = '\0';
                }
                response_map.erase(it);
            }
            xSemaphoreGive(response_map_mutex);
            return status;
        }
        xSemaphoreGive(response_map_mutex);
    }
    return CommandStatus::NOT_FOUND;
}

uint32_t IM920sL::sleep_async()
{
    return send_command_async("DSRX", CommandPriority::URGENT);
}

uint32_t IM920sL::wakeup_async()
{
    return send_command_async("WAKEUP", CommandPriority::URGENT);
}

uint32_t IM920sL::set_channel_async(const uint8_t channel)
{
    if (channel < 1 || channel > 45 || channel == 30)
    {
        ESP_LOGE(TAG, "Invalid channel number: %d. Valid range is 1-45, excluding 30.", channel);
        return 0;
    }
    char command[16];
    send_command_async("ENWR", CommandPriority::URGENT);
    snprintf(command, sizeof(command), "STCH %02d", channel);
    return send_command_async(command, CommandPriority::URGENT);
}

esp_err_t IM920sL::wait_for_response(const uint32_t command_id, const char* command_name, char* response_buffer,
                                     const size_t buffer_size, const TickType_t timeout)
{
    const TickType_t start_time = xTaskGetTickCount();
    while (true)
    {
        if (const CommandStatus status = get_command_response(command_id, response_buffer, buffer_size);
            status != CommandStatus::PENDING && status != CommandStatus::NOT_FOUND)
        {
            // Final status received (SUCCESS, FAILED, or TIMEOUT from command processor)
            switch (status)
            {
            case CommandStatus::SUCCESS:
                ESP_LOGI(TAG, "Response for %s (ID %lu): SUCCESS", command_name, command_id);
                return ESP_OK;
            case CommandStatus::FAILED:
                ESP_LOGW(TAG, "Response for %s (ID %lu): FAILED", command_name, command_id);
                return ESP_FAIL;
            case CommandStatus::TIMEOUT:
                ESP_LOGW(TAG, "Response for %s (ID %lu): TIMEOUT from processor", command_name, command_id);
                return ESP_ERR_TIMEOUT;
            default:
                ESP_LOGE(TAG, "Unexpected status for %s (ID %lu): %d", command_name, command_id,
                         static_cast<int>(status));
                return ESP_FAIL;
            }
        }

        if (xTaskGetTickCount() - start_time > timeout)
        {
            // This is a timeout within this waiting function itself.
            ESP_LOGW(TAG, "Timeout in wait_for_response waiting for '%s' (ID %lu)", command_name, command_id);
            return ESP_ERR_TIMEOUT;
        }

        vTaskDelay(pdMS_TO_TICKS(100)); // Poll every 100ms
    }
}

uint32_t IM920sL::generate_command_id()
{
    return next_command_id++;
}

// ReSharper disable once CppDFAConstantParameter
void IM920sL::store_response(const uint32_t id, const CommandStatus status, const std::string& response)
{
    if (xSemaphoreTake(response_map_mutex, portMAX_DELAY) == pdTRUE)
    {
        response_map[id] = {status, response};
        xSemaphoreGive(response_map_mutex);
    }
}

void IM920sL::uart_event_task_static(void* arg)
{
    static_cast<IM920sL*>(arg)->uart_event_task();
}

// ReSharper disable once CppDFAUnreachableFunctionCall
void IM920sL::uart_event_task()
{
    std::vector<uint8_t> data(RX_BUF_SIZE);
    while (true)
    {
        if (const int len = uart_read_bytes(uart_num, data.data(), RX_BUF_SIZE - 1, pdMS_TO_TICKS(20)); len > 0)
        {
            // If no command is active, this is unsolicited data
            if (last_sent_command_id.load() == 0)
            {
                if (data_received_callback)
                {
                    data[len] = '\0';
                    std::string unsolicited_data(reinterpret_cast<char*>(data.data()), len);
                    // Simple processing for unsolicited data: treat line by line
                    // A more complex handler could be implemented if needed
                    data_received_callback(unsolicited_data);
                }
            }
            else
            {
                // A command is active, append to the shared response buffer
                if (xSemaphoreTake(response_buffer_mutex, portMAX_DELAY) == pdTRUE)
                {
                    response_buffer.insert(response_buffer.end(), data.begin(), data.begin() + len);
                    xSemaphoreGive(response_buffer_mutex);
                }
            }
        }
    }
}

void IM920sL::command_processor_task_static(void* arg)
{
    static_cast<IM920sL*>(arg)->command_processor_task();
}

// ReSharper disable once CppDFAUnreachableFunctionCall
void IM920sL::command_processor_task()
{
    while (true)
    {
        CommandRequest request{};
        if (xQueueReceive(command_queue, &request, portMAX_DELAY))
        {
            ESP_LOGI(
                TAG, "Processing command ID %lu: %s, Priority: %d, TTL: %lu, Remain ticks: %lu, Response timeout: %lu",
                request.id, request.command, static_cast<int>(request.priority),
                request.ttl,
                (request.ttl == portMAX_DELAY) ? 0 : (request.ttl - (xTaskGetTickCount() - request.issue_time)),
                request.response_timeout);
            if (request.ttl != portMAX_DELAY && (xTaskGetTickCount() - request.issue_time) > request.ttl)
            {
                ESP_LOGW(TAG, "Command ID %lu expired in queue.", request.id);
                store_response(request.id, CommandStatus::TIMEOUT, "Command expired");
                continue;
            }

            if (xSemaphoreTake(command_lock, portMAX_DELAY) == pdFALSE) continue;

            // Clear response buffer before sending a new command
            if (xSemaphoreTake(response_buffer_mutex, portMAX_DELAY) == pdTRUE)
            {
                response_buffer.clear();
                xSemaphoreGive(response_buffer_mutex);
            }

            std::string command_str = request.command;
            // Handle special commands
            if (command_str == "WAKEUP")
            {
                uart_write_bytes(uart_num, "?", 1);
                vTaskDelay(pdMS_TO_TICKS(500));
                command_str = "ENRX";
            }

            // Send the command
            last_sent_command_id.store(request.id);
            std::string cmd_with_crlf = command_str + "\r\n";
            uart_write_bytes(uart_num, cmd_with_crlf.c_str(), cmd_with_crlf.length());
            ESP_LOGI(TAG, "Sent (ID: %lu): %s", request.id, command_str.c_str());

            const TickType_t response_start_time = xTaskGetTickCount();
            size_t last_len = 0;
            bool response_started = false;
            bool timeout = false;

            while (true)
            {
                if ((xTaskGetTickCount() - response_start_time) > request.response_timeout)
                {
                    ESP_LOGE(TAG, "Timeout waiting for response for command ID %lu", request.id);
                    store_response(request.id, CommandStatus::TIMEOUT, "Command response timeout");
                    timeout = true;
                    break;
                }

                size_t current_len = 0;
                if (xSemaphoreTake(response_buffer_mutex, portMAX_DELAY) == pdTRUE)
                {
                    current_len = response_buffer.size();
                    xSemaphoreGive(response_buffer_mutex);
                }

                if (!response_started && current_len > 0)
                {
                    response_started = true;
                    last_len = current_len;
                }
                else if (response_started)
                {
                    if (last_len == current_len)
                    {
                        break;
                    }
                    last_len = current_len;
                }
                vTaskDelay(TX_INTER_PACKET_TIMEOUT);
            }

            if (!timeout)
            {
                std::string final_response_str;
                if (xSemaphoreTake(response_buffer_mutex, portMAX_DELAY) == pdTRUE)
                {
                    if (!response_buffer.empty())
                    {
                        final_response_str.assign(response_buffer.begin(), response_buffer.end());
                    }
                    xSemaphoreGive(response_buffer_mutex);
                }
                ESP_LOGD(TAG, "Full response for ID %lu: %s", request.id, final_response_str.c_str());

                if (final_response_str.find("OK") != std::string::npos)
                {
                    store_response(request.id, CommandStatus::SUCCESS, final_response_str);
                }
                else if (final_response_str.find("NG") != std::string::npos)
                {
                    store_response(request.id, CommandStatus::FAILED, final_response_str);
                }
                else if (!final_response_str.empty())
                {
                    // OK/NGを含まない応答（RPRMなど）も成功として扱う
                    store_response(request.id, CommandStatus::SUCCESS, final_response_str);
                }
                else
                {
                    ESP_LOGW(TAG, "Empty response for ID %lu", request.id);
                    store_response(request.id, CommandStatus::FAILED, "Empty response");
                }
            }
            last_sent_command_id.store(0);
            xSemaphoreGive(command_lock);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}
