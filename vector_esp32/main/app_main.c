#include <stdio.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "motor_driver.h"
#include "wifi_transport.h"
#include "microros_node.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  Vector ESP32 - 2 Wheel Robot");
    ESP_LOGI(TAG, "  Motor Driver: L298N");
    ESP_LOGI(TAG, "  Control: micro-ROS");
    ESP_LOGI(TAG, "========================================");
    
    // Initialize NVS (required for WiFi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS partition was truncated, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Initialize motor driver
    ESP_LOGI(TAG, "Initializing motor driver...");
    motor_driver_init();
    
    // Initialize WiFi
    ESP_LOGI(TAG, "Initializing WiFi...");
    wifi_init_sta();
    
    // Wait for WiFi connection (BLOCKS until connected)
    ESP_LOGI(TAG, "Waiting for WiFi connection...");
    wifi_wait_for_connection();
    
    // Check if WiFi is connected before starting micro-ROS
    if (!wifi_is_connected())
    {
        ESP_LOGE(TAG, "❌ WiFi not connected! Cannot start micro-ROS agent connection.");
        ESP_LOGE(TAG, "Please check:");
        ESP_LOGE(TAG, "  1. WiFi SSID and password in menuconfig");
        ESP_LOGE(TAG, "  2. WiFi router is powered on");
        ESP_LOGE(TAG, "  3. ESP32 is in range of WiFi");
        ESP_LOGE(TAG, "System halted. Please fix WiFi and restart.");
        return;
    }
    
    // Initialize micro-ROS (blocks until connected to agent)
    ESP_LOGI(TAG, "WiFi connected! Connecting to micro-ROS agent...");
    microros_start();  // This internally creates a FreeRTOS task
    
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  System Ready!");
    ESP_LOGI(TAG, "  Listening on: /wheel_commands");
    ESP_LOGI(TAG, "  Command timeout: 500ms");
    ESP_LOGI(TAG, "========================================");
    
    // Note: microros_start() creates a FreeRTOS task internally that runs at 50Hz
    // The task continuously processes ROS messages and controls the motors
    // app_main() returns here, but the system keeps running via the micro-ROS task
}
