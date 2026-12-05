#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include <stdio.h>

#define LED_YELLOW 21
#define LED_GREEN 22
#define BUZZER 7
#define ADC_CH ADC_CHANNEL_1
#define ADC_ATTEN ADC_ATTEN_DB_12
#define BREAK_TIME 5    // seconds
#define SITTING_TIME 10 // seconds

static const char *TAG = "ADC";

uint8_t yellow_state = 0; // active high
uint8_t green_state = 0;  // active high
uint8_t buzzer_state = 1; // active low

uint32_t break_timer = 0;
uint32_t sitting_timer = 0;
uint32_t pre_break_timer = 0;

enum activity { break_now, sitting_now, break_done, pre_break };
enum activity curr_activity = break_done;

void timers() {
  if (curr_activity == break_now)
    break_timer++;
  else if (curr_activity == sitting_now)
    sitting_timer++;

  if (curr_activity == break_now && break_timer > BREAK_TIME) {
    curr_activity = break_done;
  } else if (curr_activity == sitting_now && sitting_timer > SITTING_TIME) {
    curr_activity = break_now;
  }
}

void led_switch() {
  switch (curr_activity) {
  case break_now: {
    yellow_state = 1;
    green_state = 0;
    break;
  }
  case sitting_now: {
    green_state = 1;
    yellow_state = 0;
    break;
  }
  case break_done: {
    green_state = 0;
    yellow_state = 0;
    break;
  }
  }
}

void gpio_set() {
  gpio_set_level(LED_YELLOW, yellow_state);
  gpio_set_level(LED_GREEN, green_state);
  gpio_set_level(BUZZER, buzzer_state);
}

void main_task(adc_cali_handle_t cali, adc_oneshot_unit_handle_t adc) {
  int adc_raw, adc_mv;
  while (1) {
    led_switch();

    ESP_ERROR_CHECK(adc_oneshot_read(adc, ADC_CH, &adc_raw));
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali, adc_raw, &adc_mv));

    if (adc_mv > 1000) {
      if (curr_activity == break_now)
        buzzer_state = 0;
      else if (curr_activity == break_done)
        curr_activity = sitting_now;
    } else {
      if (curr_activity == sitting_now) {
        curr_activity = pre_break;
      } else if (curr_activity == pre_break) {
        pre_break_timer++;
      }
    }

    gpio_set();
    timers();

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void digital_pins_init() {
  // digital pins init
  gpio_reset_pin(LED_YELLOW);
  gpio_set_direction(LED_YELLOW, GPIO_MODE_OUTPUT);

  gpio_reset_pin(LED_GREEN);
  gpio_set_direction(LED_GREEN, GPIO_MODE_OUTPUT);

  gpio_reset_pin(BUZZER);
  gpio_set_direction(BUZZER, GPIO_MODE_OUTPUT);
}

void app_main(void) {
  digital_pins_init();
  // ADC init
  // 1. Jednostka ADC1
  adc_oneshot_unit_handle_t adc;
  adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = ADC_UNIT_1};
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc));

  // 2. Kanał
  adc_oneshot_chan_cfg_t ch_cfg = {
      .atten = ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT, // 12 bit
  };
  ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, ADC_CH, &ch_cfg));

  // 3. Kalibracja (C6 obsługuje curve fitting)
  adc_cali_handle_t cali;
  adc_cali_curve_fitting_config_t cali_cfg = {
      .unit_id = ADC_UNIT_1,
      .chan = ADC_CH,
      .atten = ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali));

  main_task(cali, adc);
}
