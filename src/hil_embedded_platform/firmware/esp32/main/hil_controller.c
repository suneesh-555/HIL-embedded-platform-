#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "lwip/netdb.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"

#define HIL_TAG "HIL_CONTROLLER"

// WiFi configuration
#define WIFI_SSID "HIL_Robot"
#define WIFI_PASS "password123"
#define HOST_IP "192.168.4.2"
#define PORT 8888

// Motor pins
#define MOTOR_LEFT_PWM 18
#define MOTOR_LEFT_IN1 19
#define MOTOR_LEFT_IN2 21
#define MOTOR_RIGHT_PWM 22
#define MOTOR_RIGHT_IN1 23
#define MOTOR_RIGHT_IN2 25

// PWM configuration
#define PWM_FREQ 5000
#define PWM_RESOLUTION LEDC_TIMER_8_BIT

// IMU I2C pins
#define I2C_SDA 26
#define I2C_SCL 27

// Packet structure (must match PC side)
typedef struct __attribute__((packed)) {
    uint32_t timestamp;
    float target_v;
    float target_w;
    float current_x;
    float current_y;
    float current_theta;
    float battery_voltage;
    uint8_t checksum;
} udp_packet_t;

// Global variables
static int sock = -1;
static struct sockaddr_in dest_addr;
static udp_packet_t tx_packet, rx_packet;
static float current_v = 0.0, current_w = 0.0;
static float integral_left = 0.0, integral_right = 0.0;
static float prev_error_left = 0.0, prev_error_right = 0.0;

// PID constants
#define KP 2.0
#define KI 0.5
#define KD 0.1
#define INTEGRAL_LIMIT 10.0

// Function prototypes
static void wifi_init_softap(void);
static void udp_server_task(void *pvParameters);
static void motor_control_task(void *pvParameters);
static void pid_controller(float target_v, float target_w, float dt);
static void set_motor_speed(float left_speed, float right_speed);
static uint8_t calculate_checksum(const udp_packet_t *pkt);

// WiFi AP initialization
static void wifi_init_softap(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    
    esp_netif_create_default_wifi_ap();
    
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .password = WIFI_PASS,
            .max_connection = 1,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK
        },
    };
    
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    ESP_LOGI(HIL_TAG, "WiFi AP started. SSID: %s", WIFI_SSID);
}

// Initialize motor PWM
static void motor_init(void)
{
    // Configure LEDC timer for left motor
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = PWM_RESOLUTION,
        .freq_hz = PWM_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);
    
    // Configure LEDC channel for left motor
    ledc_channel_config_t ledc_channel_left = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = MOTOR_LEFT_PWM,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&ledc_channel_left);
    
    // Configure LEDC channel for right motor
    ledc_channel_config_t ledc_channel_right = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = MOTOR_RIGHT_PWM,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&ledc_channel_right);
    
    // Configure direction pins
    gpio_set_direction(MOTOR_LEFT_IN1, GPIO_MODE_OUTPUT);
    gpio_set_direction(MOTOR_LEFT_IN2, GPIO_MODE_OUTPUT);
    gpio_set_direction(MOTOR_RIGHT_IN1, GPIO_MODE_OUTPUT);
    gpio_set_direction(MOTOR_RIGHT_IN2, GPIO_MODE_OUTPUT);
}

// Set motor speeds
static void set_motor_speed(float left_speed, float right_speed)
{
    // Left motor direction
    if (left_speed >= 0) {
        gpio_set_level(MOTOR_LEFT_IN1, 1);
        gpio_set_level(MOTOR_LEFT_IN2, 0);
    } else {
        gpio_set_level(MOTOR_LEFT_IN1, 0);
        gpio_set_level(MOTOR_LEFT_IN2, 1);
        left_speed = -left_speed;
    }
    
    // Right motor direction
    if (right_speed >= 0) {
        gpio_set_level(MOTOR_RIGHT_IN1, 1);
        gpio_set_level(MOTOR_RIGHT_IN2, 0);
    } else {
        gpio_set_level(MOTOR_RIGHT_IN1, 0);
        gpio_set_level(MOTOR_RIGHT_IN2, 1);
        right_speed = -right_speed;
    }
    
    // Limit speeds
    if (left_speed > 1.0) left_speed = 1.0;
    if (right_speed > 1.0) right_speed = 1.0;
    
    // Set PWM duty
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(left_speed * 255));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, (uint32_t)(right_speed * 255));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

// PID controller implementation
static void pid_controller(float target_v, float target_w, float dt)
{
    // Convert to individual wheel speeds
    float wheel_base = 0.3;  // meters
    float wheel_radius = 0.05;  // meters
    
    float target_left = target_v - (target_w * wheel_base / 2.0);
    float target_right = target_v + (target_w * wheel_base / 2.0);
    
    // Simple model: assume current speeds are proportional to previous command
    float error_left = target_left - current_v;
    float error_right = target_right - current_v;
    
    // PID calculation
    integral_left += error_left * dt;
    integral_right += error_right * dt;
    
    // Anti-windup
    if (integral_left > INTEGRAL_LIMIT) integral_left = INTEGRAL_LIMIT;
    if (integral_left < -INTEGRAL_LIMIT) integral_left = -INTEGRAL_LIMIT;
    if (integral_right > INTEGRAL_LIMIT) integral_right = INTEGRAL_LIMIT;
    if (integral_right < -INTEGRAL_LIMIT) integral_right = -INTEGRAL_LIMIT;
    
    float derivative_left = (error_left - prev_error_left) / dt;
    float derivative_right = (error_right - prev_error_right) / dt;
    
    float output_left = KP * error_left + KI * integral_left + KD * derivative_left;
    float output_right = KP * error_right + KI * integral_right + KD * derivative_right;
    
    // Update for next iteration
    prev_error_left = error_left;
    prev_error_right = error_right;
    
    // Apply to motors
    set_motor_speed(output_left, output_right);
}

// UDP server task
static void udp_server_task(void *pvParameters)
{
    char rx_buffer[128];
    char addr_str[128];
    
    while (1) {
        struct sockaddr_in dest_addr;
        dest_addr.sin_addr.s_addr = htonl(INADDR_ANY);
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(PORT);
        
        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(HIL_TAG, "Unable to create socket: errno %d", errno);
            vTaskDelay(5000 / portTICK_PERIOD_MS);
            continue;
        }
        
        int err = bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        if (err < 0) {
            ESP_LOGE(HIL_TAG, "Socket unable to bind: errno %d", errno);
            close(sock);
            vTaskDelay(5000 / portTICK_PERIOD_MS);
            continue;
        }
        
        ESP_LOGI(HIL_TAG, "UDP server listening on port %d", PORT);
        
        while (1) {
            struct sockaddr_in source_addr;
            socklen_t socklen = sizeof(source_addr);
            int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, 0,
                              (struct sockaddr *)&source_addr, &socklen);
            
            if (len < 0) {
                ESP_LOGE(HIL_TAG, "recvfrom failed: errno %d", errno);
                break;
            }
            
            // Process received packet
            if (len == sizeof(udp_packet_t)) {
                memcpy(&rx_packet, rx_buffer, sizeof(udp_packet_t));
                
                // Prepare response
                tx_packet.timestamp = esp_timer_get_time() / 1000;  // milliseconds
                tx_packet.target_v = rx_packet.target_v;
                tx_packet.target_w = rx_packet.target_w;
                tx_packet.current_x = 0;  // Would come from odometry
                tx_packet.current_y = 0;
                tx_packet.current_theta = 0;
                tx_packet.battery_voltage = 3.7 * 4;  // Example 4S LiPo
                tx_packet.checksum = calculate_checksum(&tx_packet);
                
                // Send response
                sendto(sock, &tx_packet, sizeof(tx_packet), 0,
                      (struct sockaddr *)&source_addr, sizeof(source_addr));
            }
        }
        
        close(sock);
    }
}

// Motor control task
static void motor_control_task(void *pvParameters)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t frequency = pdMS_TO_TICKS(10);  // 100Hz
    
    while (1) {
        vTaskDelayUntil(&last_wake_time, frequency);
        
        // Run PID controller at 100Hz
        pid_controller(rx_packet.target_v, rx_packet.target_w, 0.01);
    }
}

// Calculate XOR checksum
static uint8_t calculate_checksum(const udp_packet_t *pkt)
{
    uint8_t checksum = 0;
    const uint8_t *bytes = (const uint8_t *)pkt;
    for (int i = 0; i < sizeof(udp_packet_t) - 1; i++) {
        checksum ^= bytes[i];
    }
    return checksum;
}

void app_main(void)
{
    ESP_LOGI(HIL_TAG, "Starting HIL Embedded Controller");
    
    // Initialize WiFi in AP mode
    wifi_init_softap();
    
    // Initialize motors
    motor_init();
    
    // Create tasks
    xTaskCreate(udp_server_task, "udp_server", 4096, NULL, 5, NULL);
    xTaskCreate(motor_control_task, "motor_control", 2048, NULL, 5, NULL);
    
    ESP_LOGI(HIL_TAG, "System ready");
}
