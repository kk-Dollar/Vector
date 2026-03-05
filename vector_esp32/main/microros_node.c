#include "microros_node.h"
#include "motor_driver.h"

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32_multi_array.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <rmw_microros/rmw_microros.h>
#include <uros_network_interfaces.h>

static const char *TAG = "MICROROS";

/* micro-ROS objects */
static rclc_support_t support;
static rcl_node_t node;
static rcl_subscription_t cmd_sub;
static rclc_executor_t executor;

/* Messages */
static std_msgs__msg__Float32MultiArray cmd_msg;
static float cmd_data[2];
static float last_cmd[2] = {0.0f, 0.0f};  // Store last command
static int64_t last_cmd_time_ms = 0;      // Timestamp of last ROS command

#define CMD_TIMEOUT_MS 500  // Stop motors if no ROS command for 500ms

/* ---------- ROS → Motor Driver ---------- */
static void cmd_cb(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *msg =
        (const std_msgs__msg__Float32MultiArray *)msgin;

    if (msg->data.size < 2)
        return;

    last_cmd[0] = msg->data.data[0];
    last_cmd[1] = msg->data.data[1];
    last_cmd_time_ms = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "CMD: L=%.2f R=%.2f", last_cmd[0], last_cmd[1]);
}

/* ---------- MAIN micro-ROS TASK ---------- */
static void microros_task(void *arg)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();

    ESP_LOGI(TAG, "micro-ROS task starting");

    /* Subscriber: wheel command */
    rclc_subscription_init_default(
        &cmd_sub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "/wheel_commands"
    );

    /* Message init */
    std_msgs__msg__Float32MultiArray__init(&cmd_msg);

    cmd_msg.data.capacity = 2;
    cmd_msg.data.size = 0;
    cmd_msg.data.data = cmd_data;

    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_subscription(
        &executor, &cmd_sub, &cmd_msg, &cmd_cb, ON_NEW_DATA
    );

    ESP_LOGI(TAG, "micro-ROS ready - listening on /wheel_commands");

    while (1)
    {
        int64_t now_ms = esp_timer_get_time() / 1000;

        /* Check if ROS command has timed out */
        float cmd_l, cmd_r;
        if ((now_ms - last_cmd_time_ms) > CMD_TIMEOUT_MS)
        {
            /* No recent ROS command - send stop */
            cmd_l = 0.0f;
            cmd_r = 0.0f;
        }
        else
        {
            /* Recent command - forward it */
            cmd_l = last_cmd[0];
            cmd_r = last_cmd[1];
        }
        
        motor_driver_set_velocity(cmd_l, cmd_r);

        rclc_executor_spin_some(&executor, 0);
        vTaskDelay(pdMS_TO_TICKS(20)); // 50 Hz
    }
}

void microros_start(void)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_ret_t ret;
    int retry_count = 0;
    const int MAX_RETRIES = 50;

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  Waiting for micro-ROS agent");
    ESP_LOGI(TAG, "  IP: %s, Port: %s", CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
    ESP_LOGI(TAG, "========================================");

    while (retry_count < MAX_RETRIES)
    {
        // Configure agent IP and port
        rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
        ret = rcl_init_options_init(&init_options, allocator);
        if (ret != RCL_RET_OK)
        {
            ESP_LOGW(TAG, "[%d/%d] Failed to init options", retry_count + 1, MAX_RETRIES);
            vTaskDelay(pdMS_TO_TICKS(500));
            retry_count++;
            continue;
        }

        rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
        ret = rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options);
        if (ret != RMW_RET_OK)
        {
            ESP_LOGW(TAG, "[%d/%d] Failed to set UDP address", retry_count + 1, MAX_RETRIES);
            rcl_ret_t fini_ret = rcl_init_options_fini(&init_options);
            (void)fini_ret;
            vTaskDelay(pdMS_TO_TICKS(500));
            retry_count++;
            continue;
        }

        ESP_LOGI(TAG, "[%d/%d] Attempting connection to agent...", retry_count + 1, MAX_RETRIES);

        ret = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
        if (ret != RCL_RET_OK)
        {
            ESP_LOGW(TAG, "[%d/%d] Agent not available (code %ld)", retry_count + 1, MAX_RETRIES, (long)ret);
            rcl_ret_t fini_ret = rcl_init_options_fini(&init_options);
            (void)fini_ret;
            vTaskDelay(pdMS_TO_TICKS(500));
            retry_count++;
            continue;
        }
        ESP_LOGI(TAG, "Support initialized successfully");

        ret = rclc_node_init_default(&node, "vector_esp32_node", "", &support);
        if (ret != RCL_RET_OK)
        {
            ESP_LOGW(TAG, "Failed to init node (attempt %d/%d)", retry_count + 1, MAX_RETRIES);
            vTaskDelay(pdMS_TO_TICKS(500));
            retry_count++;
            continue;
        }
        ESP_LOGI(TAG, "Node created: vector_esp32_node");

        // Success!
        ESP_LOGI(TAG, "Agent reachable, starting micro-ROS task");
        xTaskCreate(microros_task, "microros", 8192, NULL, 6, NULL);
        return;
    }

    ESP_LOGE(TAG, "Failed to connect to agent after %d attempts", MAX_RETRIES);
}
