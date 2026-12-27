#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/adc.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/battery_state.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microros/custom_transport.h>
#include <rmw_microros/time_sync.h>
#include <rmw_microxrcedds_c/config.h>
#include <rosidl_runtime_c/string_functions.h>

#include "esp32_serial_transport.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "odom.h"
#include "pid.h"

/* ============================================================
   CTBOT micro-ROS firmware (seri A: UART0)

   - /cmd_vel  (geometry_msgs/Twist)          -> hedef v, w (PID)
   - /cmd_pwm  (std_msgs/Int32MultiArray)     -> [sol, sag] ham duty x1000
                                                  (-1000..1000, +/-600 sinir)
                                                  PID'i baypas eder; 500 ms
                                                  gelmezse durur; /cmd_vel
                                                  gelince PID'e doner.
   - /odom     (nav_msgs/Odometry)             <- enkoder + PID
   - /battery  (sensor_msgs/BatteryState)      <- GPIO36 pil bolucu, 1 Hz
   - /encoder/counts (std_msgs/Int32MultiArray, 5 Hz, salt-okunur teshis)
        [sol_x4, sag_x4, sol_A_yukselen, sag_A_yukselen]
        A_yukselen yalnizca yukselen kenar (1 teker turu = 209); -1 = yok.
   - 500 ms watchdog: komut gelmezse motorlar durur
   - Kontrol dongusu 50 Hz (core 1), micro-ROS (core 0)
   - UART0 ayni zamanda konsol; loglar KAPALI (XRCE bozulmasin)
   ============================================================ */

#define CMD_TIMEOUT_MS 500
#define RAW_PWM_TIMEOUT_MS 500
#define RAW_PWM_LIMIT 1000   /* binde duty: 1000 = %100; motor.c 0.60'ta sinirlar */

static volatile float g_target_v = 0.0f;
static volatile float g_target_w = 0.0f;
static volatile TickType_t g_last_cmd_tick = 0;
static volatile int g_cmd_seen = 0;

static volatile int32_t g_raw_left = 0;
static volatile int32_t g_raw_right = 0;
static volatile TickType_t g_raw_last_tick = 0;
static volatile int g_raw_seen = 0;

static portMUX_TYPE g_odom_mux = portMUX_INITIALIZER_UNLOCKED;
static odom_t g_odom;

static rcl_publisher_t g_odom_pub;
static volatile int g_pub_fail = 0;
static nav_msgs__msg__Odometry g_odom_msg;

static rcl_publisher_t g_battery_pub;
static sensor_msgs__msg__BatteryState g_battery_msg;

static rcl_publisher_t g_enc_pub;
static std_msgs__msg__Int32MultiArray g_enc_msg;

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void cmd_vel_cb(const void *msgin)
{
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
    g_target_v = clampf((float)msg->linear.x, -MAX_LINEAR_VEL, MAX_LINEAR_VEL);
    g_target_w = clampf((float)msg->angular.z, -MAX_ANGULAR_VEL, MAX_ANGULAR_VEL);
    g_last_cmd_tick = xTaskGetTickCount();
    g_cmd_seen = 1;
    /* /cmd_vel gelirse ham PWM modundan cik (guvenlik). */
    g_raw_seen = 0;
}

static void cmd_pwm_cb(const void *msgin)
{
    const std_msgs__msg__Int32MultiArray *msg =
        (const std_msgs__msg__Int32MultiArray *)msgin;
    if (msg->data.size < 2) {
        return;
    }
    int32_t l = msg->data.data[0];
    int32_t r = msg->data.data[1];
    if (l > RAW_PWM_LIMIT) l = RAW_PWM_LIMIT;
    if (l < -RAW_PWM_LIMIT) l = -RAW_PWM_LIMIT;
    if (r > RAW_PWM_LIMIT) r = RAW_PWM_LIMIT;
    if (r < -RAW_PWM_LIMIT) r = -RAW_PWM_LIMIT;
    g_raw_left = l;
    g_raw_right = r;
    g_raw_last_tick = xTaskGetTickCount();
    g_raw_seen = 1;
    /* Ham PWM aktifken PID hedefi sifir; /cmd_vel watchdog'u devre disi. */
    g_cmd_seen = 0;
    g_target_v = 0.0f;
    g_target_w = 0.0f;
}

static void odom_timer_cb(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)timer;
    (void)last_call_time;

    odom_t o;
    portENTER_CRITICAL(&g_odom_mux);
    o = g_odom;
    portEXIT_CRITICAL(&g_odom_mux);

    const int64_t ms = rmw_uros_epoch_millis();
    g_odom_msg.header.stamp.sec = (int32_t)(ms / 1000);
    g_odom_msg.header.stamp.nanosec = (uint32_t)((ms % 1000) * 1000000);

    g_odom_msg.pose.pose.position.x = o.x;
    g_odom_msg.pose.pose.position.y = o.y;
    g_odom_msg.pose.pose.position.z = 0.0;

    const float half = o.yaw * 0.5f;
    g_odom_msg.pose.pose.orientation.x = 0.0;
    g_odom_msg.pose.pose.orientation.y = 0.0;
    g_odom_msg.pose.pose.orientation.z = sinf(half);
    g_odom_msg.pose.pose.orientation.w = cosf(half);

    g_odom_msg.twist.twist.linear.x = o.v;
    g_odom_msg.twist.twist.angular.z = o.w;

    if (rcl_publish(&g_odom_pub, &g_odom_msg, NULL) != RCL_RET_OK) {
        g_pub_fail = 1;
    }
}

static void battery_timer_cb(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)timer;
    (void)last_call_time;

    const int raw = adc1_get_raw(ADC1_CHANNEL_0);
    const float v = ((float)raw * 3.3f / 4095.0f) *
                    ((33.0f + 10.0f) / 10.0f);
    g_battery_msg.voltage = v;
    g_battery_msg.present = (v >= BATTERY_PRESENT_MIN_V);
    if (g_battery_msg.present) {
        float pct = (v - BATTERY_EMPTY_V) /
                    (BATTERY_FULL_V - BATTERY_EMPTY_V) * 100.0f;
        g_battery_msg.percentage = clampf(pct, 0.0f, 100.0f);
        g_battery_msg.power_supply_status =
            (v >= BATTERY_FULL_V - 0.2f)
                ? sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_FULL
                : sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_DISCHARGING;
    } else {
        g_battery_msg.percentage = -1.0f;
        g_battery_msg.power_supply_status =
            sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_UNKNOWN;
    }
    g_battery_msg.power_supply_health =
        sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_GOOD;
    g_battery_msg.power_supply_technology =
        sensor_msgs__msg__BatteryState__POWER_SUPPLY_TECHNOLOGY_LIPO;

    if (rcl_publish(&g_battery_pub, &g_battery_msg, NULL) != RCL_RET_OK) {
        g_pub_fail = 1;
    }
}

static void encoder_timer_cb(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)timer;
    (void)last_call_time;

    g_enc_msg.data.data[0] = (int32_t)encoder_get_count(0);
    g_enc_msg.data.data[1] = (int32_t)encoder_get_count(1);
    g_enc_msg.data.data[2] = (int32_t)encoder_get_a_rising(0);
    g_enc_msg.data.data[3] = (int32_t)encoder_get_a_rising(1);
    g_enc_msg.data.size = 4;
    if (rcl_publish(&g_enc_pub, &g_enc_msg, NULL) != RCL_RET_OK) {
        g_pub_fail = 1;
    }
}

static void control_task(void *arg)
{
    (void)arg;

    const float dt = 1.0f / (float)CONTROL_LOOP_HZ;
    TickType_t last_wake = xTaskGetTickCount();

    pid_ctrl_t pid_l, pid_r;
    pid_init(&pid_l, PID_KP, PID_KI, PID_KD, -PWM_MAX_DUTY, PWM_MAX_DUTY);
    pid_init(&pid_r, PID_KP, PID_KI, PID_KD, -PWM_MAX_DUTY, PWM_MAX_DUTY);

    float fl = 0.0f, fr = 0.0f;

    while (true) {
        encoder_update(dt);
        const float ml = encoder_get_speed_mps(0);
        const float mr = encoder_get_speed_mps(1);
        fl += 0.30f * (ml - fl);
        fr += 0.30f * (mr - fr);

        portENTER_CRITICAL(&g_odom_mux);
        odom_update(&g_odom, fl, fr, dt);
        portEXIT_CRITICAL(&g_odom_mux);

        const TickType_t now = xTaskGetTickCount();

        /* Ham PWM modu: /cmd_pwm aktifken PID baypas edilir. */
        if (g_raw_seen) {
            if (now - g_raw_last_tick > pdMS_TO_TICKS(RAW_PWM_TIMEOUT_MS)) {
                g_raw_seen = 0;
                pid_reset(&pid_l);
                pid_reset(&pid_r);
                motor_stop_all();
            } else {
                pid_reset(&pid_l);
                pid_reset(&pid_r);
                motor_set_duty(0, (float)g_raw_left / 1000.0f);
                motor_set_duty(1, (float)g_raw_right / 1000.0f);
                vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_LOOP_PERIOD_MS));
                continue;
            }
        }

        /* Watchdog: /cmd_vel gelmezse dur. */
        if (g_cmd_seen &&
            (now - g_last_cmd_tick > pdMS_TO_TICKS(CMD_TIMEOUT_MS))) {
            g_cmd_seen = 0;
            g_target_v = 0.0f;
            g_target_w = 0.0f;
            pid_reset(&pid_l);
            pid_reset(&pid_r);
            motor_stop_all();
        }

        if (!g_cmd_seen) {
            motor_stop_all();
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_LOOP_PERIOD_MS));
            continue;
        }

        float tl, tr;
        diff_drive_inverse(g_target_v, g_target_w, &tl, &tr);

        motor_set_duty(0, pid_update(&pid_l, tl, fl, dt));
        motor_set_duty(1, pid_update(&pid_r, tr, fr, dt));

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_LOOP_PERIOD_MS));
    }
}

static void micro_ros_task(void *arg)
{
    (void)arg;

    while (true) {
        /* Agent yoksa bekle; varsa oturum kur. */
        if (rmw_uros_ping_agent(100, 2) != RMW_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        rcl_allocator_t allocator = rcl_get_default_allocator();
        rclc_support_t support;
        rcl_node_t node;
        rcl_subscription_t sub;
        rcl_subscription_t sub_pwm;
        geometry_msgs__msg__Twist cmd_msg;
        std_msgs__msg__Int32MultiArray raw_msg;
        rcl_timer_t odom_timer;
        rcl_timer_t battery_timer;
        rcl_timer_t encoder_timer;
        rclc_executor_t executor;

        if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        rmw_uros_sync_session(1000);

        if (rclc_node_init_default(&node, "ctbot_esp32", "", &support) != RCL_RET_OK) {
            rclc_support_fini(&support);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        geometry_msgs__msg__Twist__init(&cmd_msg);
        if (rclc_subscription_init_default(
                &sub, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                "/cmd_vel") != RCL_RET_OK) {
            geometry_msgs__msg__Twist__fini(&cmd_msg);
            rcl_node_fini(&node);
            rclc_support_fini(&support);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        std_msgs__msg__Int32MultiArray__init(&raw_msg);
        if (!rosidl_runtime_c__int32__Sequence__init(&raw_msg.data, 2) ||
            rclc_subscription_init_default(
                &sub_pwm, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                "/cmd_pwm") != RCL_RET_OK) {
            std_msgs__msg__Int32MultiArray__fini(&raw_msg);
            geometry_msgs__msg__Twist__fini(&cmd_msg);
            rcl_subscription_fini(&sub, &node);
            rcl_node_fini(&node);
            rclc_support_fini(&support);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        nav_msgs__msg__Odometry__init(&g_odom_msg);
        rosidl_runtime_c__String__assign(&g_odom_msg.header.frame_id, "odom");
        rosidl_runtime_c__String__assign(&g_odom_msg.child_frame_id, "base_link");
        sensor_msgs__msg__BatteryState__init(&g_battery_msg);

        if (rclc_publisher_init_default(
                &g_odom_pub, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                "/odom") != RCL_RET_OK) {
            geometry_msgs__msg__Twist__fini(&cmd_msg);
            std_msgs__msg__Int32MultiArray__fini(&raw_msg);
            sensor_msgs__msg__BatteryState__fini(&g_battery_msg);
            rcl_subscription_fini(&sub_pwm, &node);
            rcl_subscription_fini(&sub, &node);
            rcl_node_fini(&node);
            rclc_support_fini(&support);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (rclc_publisher_init_default(
                &g_battery_pub, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
                "/battery") != RCL_RET_OK) {
            geometry_msgs__msg__Twist__fini(&cmd_msg);
            std_msgs__msg__Int32MultiArray__fini(&raw_msg);
            nav_msgs__msg__Odometry__fini(&g_odom_msg);
            sensor_msgs__msg__BatteryState__fini(&g_battery_msg);
            rcl_subscription_fini(&sub_pwm, &node);
            rcl_subscription_fini(&sub, &node);
            rcl_publisher_fini(&g_odom_pub, &node);
            rcl_node_fini(&node);
            rclc_support_fini(&support);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        std_msgs__msg__Int32MultiArray__init(&g_enc_msg);
        if (!rosidl_runtime_c__int32__Sequence__init(&g_enc_msg.data, 4) ||
            rclc_publisher_init_default(
                &g_enc_pub, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
                "/encoder/counts") != RCL_RET_OK) {
            geometry_msgs__msg__Twist__fini(&cmd_msg);
            std_msgs__msg__Int32MultiArray__fini(&raw_msg);
            std_msgs__msg__Int32MultiArray__fini(&g_enc_msg);
            nav_msgs__msg__Odometry__fini(&g_odom_msg);
            sensor_msgs__msg__BatteryState__fini(&g_battery_msg);
            rcl_subscription_fini(&sub_pwm, &node);
            rcl_subscription_fini(&sub, &node);
            rcl_publisher_fini(&g_battery_pub, &node);
            rcl_publisher_fini(&g_odom_pub, &node);
            rcl_node_fini(&node);
            rclc_support_fini(&support);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (rclc_timer_init_default2(
                &odom_timer, &support, RCL_MS_TO_NS(50), odom_timer_cb, true) != RCL_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (rclc_timer_init_default2(
                &battery_timer, &support, RCL_MS_TO_NS(1000), battery_timer_cb, true) != RCL_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (rclc_timer_init_default2(
                &encoder_timer, &support, RCL_MS_TO_NS(200), encoder_timer_cb, true) != RCL_RET_OK) {
            rcl_publisher_fini(&g_enc_pub, &node);
            std_msgs__msg__Int32MultiArray__fini(&g_enc_msg);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (rclc_executor_init(&executor, &support.context, 5, &allocator) != RCL_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        rclc_executor_add_subscription(&executor, &sub, &cmd_msg, &cmd_vel_cb, ON_NEW_DATA);
        rclc_executor_add_subscription(&executor, &sub_pwm, &raw_msg, &cmd_pwm_cb, ON_NEW_DATA);
        rclc_executor_add_timer(&executor, &odom_timer);
        rclc_executor_add_timer(&executor, &battery_timer);
        rclc_executor_add_timer(&executor, &encoder_timer);

        /* Agent bagli kaldigi surece calis; publish hatasi -> yeniden baglan. */
        g_pub_fail = 0;
        TickType_t last_sync_tick = xTaskGetTickCount();
        while (true) {
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
            vTaskDelay(pdMS_TO_TICKS(5));
            if (g_pub_fail) {
                break;
            }
            /* Periyodik saat senkronu: ESP32 epoch kaymasini sinirla.
             * Sadece baglantida bir kez senkronlamak ~1000 ppm kaymaya
             * ve /odom damgasinin Pi/PC saatinden geri kalmasina yol
             * aciyordu (SLAM 'queue is full'). */
            if ((xTaskGetTickCount() - last_sync_tick) >= pdMS_TO_TICKS(5000)) {
                last_sync_tick = xTaskGetTickCount();
                (void)rmw_uros_sync_session(100);
            }
        }

        rclc_executor_fini(&executor);
        rcl_timer_fini(&encoder_timer);
        rcl_timer_fini(&battery_timer);
        rcl_timer_fini(&odom_timer);
        rcl_subscription_fini(&sub_pwm, &node);
        rcl_subscription_fini(&sub, &node);
        rcl_publisher_fini(&g_enc_pub, &node);
        rcl_publisher_fini(&g_battery_pub, &node);
        rcl_publisher_fini(&g_odom_pub, &node);
        rcl_node_fini(&node);
        rclc_support_fini(&support);
        geometry_msgs__msg__Twist__fini(&cmd_msg);
        std_msgs__msg__Int32MultiArray__fini(&raw_msg);
        std_msgs__msg__Int32MultiArray__fini(&g_enc_msg);
        nav_msgs__msg__Odometry__fini(&g_odom_msg);
        sensor_msgs__msg__BatteryState__fini(&g_battery_msg);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void app_main(void)
{
    /* Seri A: UART0 ayni zamanda konsol; loglari kapat. */
    esp_log_level_set("*", ESP_LOG_NONE);

    motor_init();
    motor_stop_all();
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC1_CHANNEL_0, ADC_ATTEN_DB_11);
    encoder_init();
    odom_reset(&g_odom);

    static size_t uart_port = UART_NUM_0;
    rmw_uros_set_custom_transport(
        true,
        (void *)&uart_port,
        esp32_serial_open,
        esp32_serial_close,
        esp32_serial_write,
        esp32_serial_read);

    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros", 16384, NULL, 5, NULL, 0);
}
