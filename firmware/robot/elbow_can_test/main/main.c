/* Jonas Gerne */
#include "can_driver.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* const TAG = "Elbow CAN test";

enum {
    CAN_TX_PIN = GPIO_NUM_1,
    CAN_RX_PIN = GPIO_NUM_0,
    CAN_BAUDRATE = 1000000,
    STEPPER_ELBOW_DIR_PIN = GPIO_NUM_6,
    STEPPER_ELBOW_STEP_PIN = GPIO_NUM_7,
};

enum {
    CAN_TEST_REQUEST_ID = 0x555,
    CAN_TEST_REPLY_ID = 0x556,
};

static void can_test_rx_task([[maybe_unused]] void *arg)
{
    uint32_t rx_id = 0;
    uint8_t rx_data[CAN_MAX_MESSAGE_SIZE] = {0};
    uint8_t rx_len = 0;

    while (true)
    {
        esp_err_t err = can_receive(
            &rx_id,
            rx_data,
            &rx_len,
            portMAX_DELAY
        );

        if (err == ESP_OK)
        {
            ESP_LOGI(TAG,
                     "CAN RX | ID=0x%03lX | DLC=%u",
                     (unsigned long)rx_id,
                     (unsigned)rx_len);

            if (rx_id == CAN_TEST_REQUEST_ID && rx_len == CAN_MAX_MESSAGE_SIZE)
            {
                err = can_send(CAN_TEST_REPLY_ID, rx_data, rx_len, 0);
                if (err != ESP_OK)
                {
                    ESP_LOGW(TAG, "CAN test reply failed: %s", esp_err_to_name(err));
                }
            }
        }
        else
        {
            ESP_LOGW(TAG,
                     "CAN RX error: %s",
                     esp_err_to_name(err));
        }
    }
}

//Test function to receive CAN messages and log them. This is useful for debugging the CAN bus.
static void can_only_test(void)
{
    ESP_LOGI(TAG, "Starting Elbow CAN-only test");

    esp_err_t err = can_init(
        CAN_TX_PIN,
        CAN_RX_PIN,
        CAN_BAUDRATE,
        NULL
    );

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "CAN initialization failed: %s",
                 esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "CAN initialized successfully");

    BaseType_t result = xTaskCreate(
        can_test_rx_task,
        "CAN test RX",
        4096,
        NULL,
        5,
        NULL
    );

    if (result != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create CAN RX task");
        return;
    }

    // Send one test message to Orin
    const uint8_t test_data[4] = {
        0x11, 0x22, 0x33, 0x44
    };

    vTaskDelay(pdMS_TO_TICKS(1000));

    err = can_send(
        0x123,
        test_data,
        sizeof(test_data),
        1000
    );

    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "CAN test frame queued");
    }
    else
    {
        ESP_LOGW(TAG, "CAN TX failed: %s",
                 esp_err_to_name(err));
    }
}

void app_main(void) {
    ESP_ERROR_CHECK(gpio_set_level(STEPPER_ELBOW_STEP_PIN, 0));
    ESP_ERROR_CHECK(gpio_set_level(STEPPER_ELBOW_DIR_PIN, 0));
    const gpio_config_t outputs = {
        .pin_bit_mask = (1ULL << STEPPER_ELBOW_STEP_PIN) | (1ULL << STEPPER_ELBOW_DIR_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&outputs));
    can_only_test();
}
