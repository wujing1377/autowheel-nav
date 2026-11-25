#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#define LEFT_PWM GPIO_NUM_32
#define LEFT_A GPIO_NUM_33
#define LEFT_B GPIO_NUM_25
#define RIGHT_PWM GPIO_NUM_26
#define RIGHT_A GPIO_NUM_27
#define RIGHT_B GPIO_NUM_13
#define ESTOP_PIN GPIO_NUM_19
#define STATUS_LED_PIN GPIO_NUM_2
#define PWM_MODE LEDC_HIGH_SPEED_MODE
#define PWM_COUNT (1U << 10)
#define DUTY_SCALE 1000
#define TRIM_MIN_PM 500
#define TRIM_MAX_PM 1500
#define TRIM_DEFAULT_PM 1000
#define COMMAND_TIMEOUT_US 150000
#define REVERSE_PAUSE_US 40000
#define ESTOP_BLINK_US 200000
#define FRAME_CAPACITY 64
#define NVS_NAMESPACE "trim"

typedef struct {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    gpio_num_t pwm_pin;
    ledc_channel_t channel;
    int applied;
    int last_direction;
    int64_t stopped_us;
    bool coasting;
} wheel_t;

typedef struct {
    unsigned sequence;
    char mode;
    bool led;
    int left;
    int right;
} command_t;

static wheel_t left = {
    .pin_a = LEFT_A, .pin_b = LEFT_B, .pwm_pin = LEFT_PWM, .channel = LEDC_CHANNEL_0,
};
static wheel_t right = {
    .pin_a = RIGHT_A, .pin_b = RIGHT_B, .pwm_pin = RIGHT_PWM, .channel = LEDC_CHANNEL_1,
};

static int left_trim_pm = TRIM_DEFAULT_PM;
static int right_trim_pm = TRIM_DEFAULT_PM;

static bool jumper_estop(void)
{
    return gpio_get_level(ESTOP_PIN) != 0;
}

static bool valid_trim(int permille)
{
    return permille >= TRIM_MIN_PM && permille <= TRIM_MAX_PM;
}

static void load_trim_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    left_trim_pm = TRIM_DEFAULT_PM;
    right_trim_pm = TRIM_DEFAULT_PM;
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    int32_t stored_left = TRIM_DEFAULT_PM;
    int32_t stored_right = TRIM_DEFAULT_PM;
    if (nvs_get_i32(handle, "left_pm", &stored_left) == ESP_OK && valid_trim((int)stored_left)) {
        left_trim_pm = (int)stored_left;
    }
    if (nvs_get_i32(handle, "right_pm", &stored_right) == ESP_OK && valid_trim((int)stored_right)) {
        right_trim_pm = (int)stored_right;
    }
    nvs_close(handle);
}

static bool save_trim_nvs(int new_left_pm, int new_right_pm)
{
    if (!valid_trim(new_left_pm) || !valid_trim(new_right_pm)) {
        return false;
    }
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_set_i32(handle, "left_pm", (int32_t)new_left_pm);
    if (err == ESP_OK) {
        err = nvs_set_i32(handle, "right_pm", (int32_t)new_right_pm);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        return false;
    }
    left_trim_pm = new_left_pm;
    right_trim_pm = new_right_pm;
    return true;
}

static int scale_duty(int duty, int trim_pm)
{
    if (duty == 0) {
        return 0;
    }
    const int sign = duty > 0 ? 1 : -1;
    int magnitude = (abs(duty) * trim_pm + 500) / 1000;
    if (magnitude > DUTY_SCALE) {
        magnitude = DUTY_SCALE;
    }
    return sign * magnitude;
}

static void set_direction(const wheel_t *wheel, bool a, bool b)
{
    ESP_ERROR_CHECK(gpio_set_level(wheel->pin_a, a));
    ESP_ERROR_CHECK(gpio_set_level(wheel->pin_b, b));
}

static void init_pwm_channel(const wheel_t *wheel)
{
    const ledc_channel_config_t config = {
        .gpio_num = wheel->pwm_pin,
        .speed_mode = PWM_MODE,
        .channel = wheel->channel,
        .timer_sel = LEDC_TIMER_0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&config));
}

static void set_pwm(const wheel_t *wheel, int magnitude)
{
    if (magnitude == 0 || magnitude == DUTY_SCALE) {
        ESP_ERROR_CHECK(ledc_stop(PWM_MODE, wheel->channel, magnitude == DUTY_SCALE));
        return;
    }
    const unsigned counts = (magnitude * PWM_COUNT + DUTY_SCALE / 2) / DUTY_SCALE;
    ESP_ERROR_CHECK(ledc_set_duty(PWM_MODE, wheel->channel, counts));
    ESP_ERROR_CHECK(ledc_update_duty(PWM_MODE, wheel->channel));
}

static void init_pwm(void)
{
    ESP_ERROR_CHECK(gpio_set_level(left.pin_a, 0));
    ESP_ERROR_CHECK(gpio_set_level(left.pin_b, 0));
    ESP_ERROR_CHECK(gpio_set_level(right.pin_a, 0));
    ESP_ERROR_CHECK(gpio_set_level(right.pin_b, 0));
    ESP_ERROR_CHECK(gpio_set_level(left.pwm_pin, 0));
    ESP_ERROR_CHECK(gpio_set_level(right.pwm_pin, 0));
    ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_PIN, 0));
    const gpio_config_t safe_pins = {
        .pin_bit_mask = (UINT64_C(1) << left.pin_a) | (UINT64_C(1) << left.pin_b) |
                        (UINT64_C(1) << right.pin_a) | (UINT64_C(1) << right.pin_b) |
                        (UINT64_C(1) << left.pwm_pin) | (UINT64_C(1) << right.pwm_pin) |
                        (UINT64_C(1) << STATUS_LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&safe_pins));
    const gpio_config_t jumper_config = {
        .pin_bit_mask = UINT64_C(1) << ESTOP_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&jumper_config));
    const ledc_timer_config_t timer = {
        .speed_mode = PWM_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = CONFIG_BASE_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    init_pwm_channel(&left);
    init_pwm_channel(&right);
}

static void apply_wheel(wheel_t *wheel, int duty, bool coast, int64_t now_us)
{
    const int direction = (duty > 0) - (duty < 0);
    if (direction && wheel->last_direction && direction != wheel->last_direction &&
            (wheel->applied || wheel->coasting || now_us - wheel->stopped_us < REVERSE_PAUSE_US)) {
        duty = 0;
    }
    if (wheel->applied == duty && wheel->coasting == coast) {
        return;
    }
    if (duty == 0 && !coast && (wheel->applied || wheel->coasting)) {
        wheel->stopped_us = now_us;
    }
    if (duty == 0) {
        if (coast) {
            set_pwm(wheel, 0);
            set_direction(wheel, true, true);
        } else {
            set_direction(wheel, false, false);
            set_pwm(wheel, 0);
        }
    } else {
        set_direction(wheel, direction > 0, direction < 0);
        set_pwm(wheel, abs(duty));
        wheel->last_direction = direction;
    }
    wheel->applied = duty;
    wheel->coasting = coast;
}

static uint16_t crc16(const char *data, size_t size)
{
    // ROM complements the seed and the result. This selects CRC-16/CCITT-FALSE.
    return (uint16_t)~esp_rom_crc16_be(0, (const uint8_t *)data, size);
}

static bool read_command(char *line, command_t *command)
{
    char *separator = strchr(line, '*');
    if (!separator || strlen(separator + 1) != 4) {
        return false;
    }
    for (size_t i = 1; i <= 4; ++i) {
        if (!isxdigit((unsigned char)separator[i])) {
            return false;
        }
    }
    if (crc16(line, separator - line) != strtoul(separator + 1, NULL, 16)) {
        return false;
    }
    *separator = '\0';
    int end = 0;
    char raw_mode = '\0';
    if (sscanf(line, "C,%5u,%c,%5d,%5d%n", &command->sequence, &raw_mode,
               &command->left, &command->right, &end) != 4 || line[end] != '\0' ||
            command->sequence > UINT16_MAX) {
        return false;
    }
    command->led = islower((unsigned char)raw_mode) != 0;
    command->mode = (char)toupper((unsigned char)raw_mode);
    if (command->mode == 'D' || command->mode == 'U') {
        return abs(command->left) <= DUTY_SCALE && abs(command->right) <= DUTY_SCALE;
    }
    if (command->mode == 'T') {
        return valid_trim(command->left) && valid_trim(command->right);
    }
    if (command->mode == 'B' || command->mode == 'C' || command->mode == 'Q') {
        return !command->left && !command->right;
    }
    return false;
}

static void send_frame(unsigned sequence, char mode, int left_val, int right_val)
{
    char line[FRAME_CAPACITY];
    int size = snprintf(line, sizeof(line), "S,%u,%c,%d,%d", sequence, mode, left_val, right_val);
    const uint16_t crc = crc16(line, size);
    size += snprintf(line + size, sizeof(line) - size, "*%04X\n", (unsigned)crc);
    uart_write_bytes(UART_NUM_0, line, size);
}

static void send_status(unsigned sequence, bool raw_drive)
{
    if (jumper_estop()) {
        send_frame(sequence, 'E', 0, 0);
        return;
    }
    const char mode = left.coasting ? 'C' : (left.applied || right.applied ? (raw_drive ? 'U' : 'D') : 'B');
    send_frame(sequence, mode, left.applied, right.applied);
}

static void update_status_led(int64_t now_us, int64_t last_command_us, bool *led_cmd)
{
    if (jumper_estop()) {
        const bool blink_on = ((now_us / ESTOP_BLINK_US) & 1) == 0;
        ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_PIN, blink_on ? 1 : 0));
        return;
    }
    if (now_us - last_command_us >= COMMAND_TIMEOUT_US) {
        *led_cmd = false;
        ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_PIN, 0));
        return;
    }
    ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_PIN, *led_cmd ? 1 : 0));
}

void app_main(void)
{
    load_trim_nvs();
    init_pwm();
    const uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0, GPIO_NUM_1, GPIO_NUM_3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    char line[FRAME_CAPACITY];
    size_t used = 0;
    bool discard = false;
    bool led_cmd = false;
    bool raw_drive = false;
    int64_t last_command_us = -COMMAND_TIMEOUT_US;
    while (true) {
        uint8_t bytes[64];
        int count = uart_read_bytes(UART_NUM_0, bytes, sizeof(bytes), pdMS_TO_TICKS(5));
        const int64_t now = esp_timer_get_time();
        if (jumper_estop()) {
            apply_wheel(&left, 0, false, now);
            apply_wheel(&right, 0, false, now);
        } else if (now - last_command_us >= COMMAND_TIMEOUT_US) {
            apply_wheel(&left, 0, true, now);
            apply_wheel(&right, 0, true, now);
        }
        update_status_led(now, last_command_us, &led_cmd);

        for (int i = 0; i < count; ++i) {
            const uint8_t byte = bytes[i];
            if (byte == '\n') {
                command_t command;
                line[used] = '\0';
                if (!discard && read_command(line, &command)) {
                    last_command_us = esp_timer_get_time();
                    if (command.mode == 'T' || command.mode == 'Q') {
                        if (command.mode == 'T') {
                            apply_wheel(&left, 0, false, last_command_us);
                            apply_wheel(&right, 0, false, last_command_us);
                            if (save_trim_nvs(command.left, command.right)) {
                                send_frame(command.sequence, 'T', left_trim_pm, right_trim_pm);
                            } else {
                                send_status(command.sequence, false);
                            }
                        } else {
                            send_frame(command.sequence, 'T', left_trim_pm, right_trim_pm);
                        }
                    } else {
                        led_cmd = command.led;
                        if (jumper_estop()) {
                            apply_wheel(&left, 0, false, last_command_us);
                            apply_wheel(&right, 0, false, last_command_us);
                            raw_drive = false;
                        } else {
                            const bool coast = command.mode == 'C';
                            raw_drive = command.mode == 'U';
                            const int out_left = command.mode == 'D'
                                ? scale_duty(command.left, left_trim_pm) : command.left;
                            const int out_right = command.mode == 'D'
                                ? scale_duty(command.right, right_trim_pm) : command.right;
                            apply_wheel(&left, out_left, coast, last_command_us);
                            apply_wheel(&right, out_right, coast, last_command_us);
                        }
                        send_status(command.sequence, raw_drive);
                    }
                    update_status_led(last_command_us, last_command_us, &led_cmd);
                }
                used = 0;
                discard = false;
            } else if (!discard && byte >= 0x20 && byte <= 0x7e && used + 1 < sizeof(line)) {
                line[used++] = (char)byte;
            } else {
                discard = true;
            }
        }
    }
}
