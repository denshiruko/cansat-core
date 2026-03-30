#pragma once
#include <atomic>
#include <functional>
#include <map>
#include <string>

#include "driver/gpio.h"
#include "driver/uart.h"

class IM920sL
{
public:
    static constexpr auto TAG = "component:IM920sL";

    static constexpr int RX_BUF_SIZE = 1024;
    static constexpr int COMMAND_QUEUE_LENGTH = 10;
    static constexpr int MAX_COMMAND_LEN = 80;

    /**
     * @enum CommandPriority
     * @brief Priority for the command queue. Urgent commands are processed first.
     */
    enum class CommandPriority
    {
        LOW,
        NORMAL,
        HIGH,
        URGENT // For critical operations like channel changes or sleep management
    };

    /**
     * @enum CommandStatus
     * @brief Status of a command sent to the module.
     */
    enum class CommandStatus
    {
        PENDING,
        SUCCESS,
        FAILED, // Received "NG"
        TIMEOUT,
        NOT_FOUND
    };

    /**
     * @brief Callback function type for handling asynchronously received data.
     * @param data The received data string.
     */
    using DataReceivedCallback = std::function<void(const std::string& data)>;

    /**
     * @brief
     * @param uart_num Port number of the UART to use for communication with the IM920SL module.
     * @param tx_pin TX pin for the UART communication.
     * @param rx_pin RX pin for the UART communication.
     */
    IM920sL(uart_port_t uart_num, gpio_num_t tx_pin, gpio_num_t rx_pin);
    ~IM920sL();


    /**
     * @brief Initialize the IM920SL module.
     * @return ESP_OK on success, or an error code on failure.
     */
    esp_err_t init();


    /**
     * @brief Asynchronously resets the IM920sL module using the 'SRST' command.
     * @return Command ID for tracking.
     */
    uint32_t reset_module_async();

    /**
     * @brief Sets the callback function for unsolicited data reception.
     * @param callback The function to be called when data is received.
     */
    void set_data_received_callback(DataReceivedCallback callback);

    /**
     * @brief Sends a command asynchronously to the module.
     * @param command The command string to send (without CRLF).
     * @param priority The priority of the command in the queue.
     * @param ttl Time to live for the command in the queue (default is portMAX_DELAY).
     * @param response_timeout Timeout for waiting for a response (default is portMAX_DELAY).
     * @return A unique command ID for tracking the response. Returns 0 on failure.
     */
    uint32_t send_command_async(const std::string& command, CommandPriority priority = CommandPriority::NORMAL,
                                TickType_t ttl = portMAX_DELAY, TickType_t response_timeout = portMAX_DELAY);

    /**
     * @brief Retrieves the response for a previously sent command.
     * @param command_id The ID of the command to check.
     * @param response_buffer Buffer to store the response.
     * @param buffer_size Size of the response buffer.
     * @return The status of the command.
     */
    CommandStatus get_command_response(uint32_t command_id, char* response_buffer, size_t buffer_size);

    // --- Helper functions for common commands ---
    /**
     * @brief Asynchronously enters continuous sleep mode (DSRX).
     * @return Command ID for tracking.
     */
    uint32_t sleep_async();

    /**
     * @brief Asynchronously wakes up from sleep mode (ENRX).
     * @return Command ID for tracking.
     */
    uint32_t wakeup_async();

    /**
     * @brief Asynchronously sets the communication channel.
     * @param channel The channel number (1-45).
     * @return Command ID for tracking.
     */
    uint32_t set_channel_async(uint8_t channel);

    /**
     * @brief Helper function to wait for a command response and log the result.
     * @param command_id The ID of the command to wait for.
     * @param command_name A descriptive name for the command for logging.
     * @param response_buffer Buffer to store the response.
     * @param buffer_size Size of the response buffer.
     * @param timeout Timeout for waiting for the response (default is 10 seconds).
     * @return ESP_OK on success, ESP_ERR_TIMEOUT if the timeout occurs, or an error code on failure.
     * This function blocks until the response is received or the timeout occurs.
     */
    esp_err_t wait_for_response(uint32_t command_id, const char* command_name, char* response_buffer,
                                size_t buffer_size, TickType_t timeout = pdMS_TO_TICKS(10000));

private:
    static constexpr TickType_t TX_INTER_PACKET_TIMEOUT = pdMS_TO_TICKS(200);

    struct CommandRequest
    {
        uint32_t id;
        CommandPriority priority;
        TickType_t issue_time;
        TickType_t ttl;
        TickType_t response_timeout;
        char command[MAX_COMMAND_LEN];
    };

    struct CommandResponse
    {
        CommandStatus status;
        std::string response_str;
    };

    // --- Hardware Configuration ---
    const uart_port_t uart_num;
    const gpio_num_t tx_pin;
    const gpio_num_t rx_pin;

    // --- RTOS Handles ---
    QueueHandle_t command_queue;
    TaskHandle_t uart_task_handle;
    TaskHandle_t command_processor_task_handle;
    SemaphoreHandle_t response_map_mutex;
    SemaphoreHandle_t command_lock; // Ensures only one command is processed at a time

    // --- UART Event Handling ---
    SemaphoreHandle_t response_buffer_mutex;
    std::vector<char> response_buffer;

    // --- State Management ---
    std::atomic<uint32_t> next_command_id{1};
    std::map<uint32_t, CommandResponse> response_map;
    DataReceivedCallback data_received_callback;
    std::atomic<uint32_t> last_sent_command_id{0};
    bool is_initialized;

    // --- Private Methods ---
    static void uart_event_task_static(void* arg);
    [[noreturn]] void uart_event_task();

    static void command_processor_task_static(void* arg);
    [[noreturn]] void command_processor_task();

    uint32_t generate_command_id();
    void store_response(uint32_t id, CommandStatus status, const std::string& response);
};
