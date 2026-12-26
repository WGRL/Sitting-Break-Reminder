#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stdint.h>

// Piny zgodne z hardware/smiw-proj.kicad_sch
#define LED_YELLOW 23        // net /led1
#define LED_GREEN 22         // net /led2
#define BUZZER 5             // net /buzz
#define ADC_CH ADC_CHANNEL_4 // net /sens, GPIO4
#define ADC_ATTEN ADC_ATTEN_DB_12

#define BREAK_TIME 5    // seconds
#define SITTING_TIME 10 // seconds

#define SAMPLE_PERIOD_MS 200 // między pomiarami układ śpi
#define ADC_SAMPLES 4        // liczba próbek do uśrednienia
#define DEBOUNCE_MS 1000     // tyle musi trwać zmiana, żeby ją uznać

// Czas po starcie bez usypiania, żeby komputer zdążył wykryć USB
#define USB_DETECT_MS 3000

// Histereza: nacisk zwiększa napięcie (czujnik do 3V3, 10k do GND)
#define SEAT_ON_MV 1000
#define SEAT_OFF_MV 800

static const char *TAG = "SITTING";

static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t cali;

static uint8_t yellow_state = 0; // active high
static uint8_t green_state = 0;  // active high
static uint8_t buzzer_state = 1; // active low

// Timery w milisekundach
static uint32_t break_timer = 0;
static uint32_t sitting_timer = 0;
static uint32_t pre_break_timer = 0;

// break_done  - fotel wolny, przerwa zaliczona
// sitting_now - użytkownik siedzi, liczymy czas siedzenia
// pre_break   - wstał przed upływem limitu; czas siedzenia jest zachowany,
//               dopóki przerwa nie potrwa BREAK_TIME
// break_now   - limit przekroczony, wymagana przerwa
enum activity { break_now, sitting_now, break_done, pre_break };
static enum activity curr_activity = break_done;

static const char *const activity_names[] = {
    [break_now] = "break_now",
    [sitting_now] = "sitting_now",
    [break_done] = "break_done",
    [pre_break] = "pre_break",
};

static void set_activity(enum activity next) {
  ESP_LOGI(TAG, "%s -> %s (siedzenie: %lu s)", activity_names[curr_activity],
           activity_names[next], (unsigned long)(sitting_timer / 1000));
  curr_activity = next;
}

// Wywoływane co SAMPLE_PERIOD_MS
static void state_machine(bool seated) {
  switch (curr_activity) {
  case break_done:
    if (seated) {
      sitting_timer = 0;
      set_activity(sitting_now);
    }
    break;

  case sitting_now:
    if (!seated) {
      pre_break_timer = 0;
      set_activity(pre_break);
      break;
    }
    sitting_timer += SAMPLE_PERIOD_MS;
    if (sitting_timer >= SITTING_TIME * 1000) {
      break_timer = 0;
      set_activity(break_now);
    }
    break;

  case pre_break:
    if (seated) {
      // Przerwa za krótka: liczymy dalej od zachowanego czasu
      set_activity(sitting_now);
      break;
    }
    pre_break_timer += SAMPLE_PERIOD_MS;
    if (pre_break_timer >= BREAK_TIME * 1000)
      set_activity(break_done);
    break;

  case break_now:
    if (seated) {
      // Nie wstał albo wrócił za wcześnie: przerwa liczona od nowa
      break_timer = 0;
      break;
    }
    break_timer += SAMPLE_PERIOD_MS;
    if (break_timer >= BREAK_TIME * 1000)
      set_activity(break_done);
    break;
  }
}

static void outputs_update(bool seated) {
  yellow_state = curr_activity == break_now;
  green_state = curr_activity == sitting_now || curr_activity == pre_break;
  // Buzzer gra tylko, gdy przerwa jest wymagana, a użytkownik nadal siedzi
  buzzer_state = !(curr_activity == break_now && seated);
}

static void gpio_set(void) {
  gpio_set_level(LED_YELLOW, yellow_state);
  gpio_set_level(LED_GREEN, green_state);
  gpio_set_level(BUZZER, buzzer_state);
}

// Średnia z ADC_SAMPLES próbek. Błąd nie resetuje układu, bo to
// skasowałoby zmierzony czas siedzenia.
static esp_err_t adc_read_mv(int *mv) {
  int sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    int raw;
    esp_err_t err = adc_oneshot_read(adc, ADC_CH, &raw);
    if (err != ESP_OK)
      return err;
    sum += raw;
  }
  return adc_cali_raw_to_voltage(cali, sum / ADC_SAMPLES, mv);
}

// Zwraca odfiltrowany stan fotela (histereza + debounce)
static bool seat_check(void) {
  static bool seated = false;
  static uint32_t change_timer = 0;

  int mv;
  esp_err_t err = adc_read_mv(&mv);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Błąd odczytu ADC: %s", esp_err_to_name(err));
    return seated; // zostaje ostatni znany stan
  }

  bool reading = seated ? mv > SEAT_OFF_MV : mv > SEAT_ON_MV;
  if (reading == seated) {
    change_timer = 0;
  } else {
    change_timer += SAMPLE_PERIOD_MS;
    if (change_timer >= DEBOUNCE_MS) {
      seated = reading;
      change_timer = 0;
      ESP_LOGI(TAG, "Fotel %s (%d mV)", seated ? "zajęty" : "wolny", mv);
    }
  }
  return seated;
}

static void main_task(void) {
  TickType_t last_wake = xTaskGetTickCount();
  while (1) {
    bool seated = seat_check();
    state_machine(seated);
    outputs_update(seated);
    gpio_set();

    // Stały okres pętli. W trakcie czekania układ sam wchodzi w light sleep.
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
  }
}

static void digital_pins_init(void) {
  gpio_reset_pin(LED_YELLOW);
  gpio_reset_pin(LED_GREEN);
  gpio_reset_pin(BUZZER);

  // Poziomy przed włączeniem wyjść, żeby buzzer nie pisnął przy starcie
  gpio_set();

  gpio_set_direction(LED_YELLOW, GPIO_MODE_OUTPUT);
  gpio_set_direction(LED_GREEN, GPIO_MODE_OUTPUT);
  gpio_set_direction(BUZZER, GPIO_MODE_OUTPUT);
}

static void adc_init(void) {
  // 1. Jednostka ADC1
  adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = ADC_UNIT_1};
  ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc));

  // 2. Kanał
  adc_oneshot_chan_cfg_t ch_cfg = {
      .atten = ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT, // 12 bit
  };
  ESP_ERROR_CHECK(adc_oneshot_config_channel(adc, ADC_CH, &ch_cfg));

  // 3. Kalibracja (C6 obsługuje curve fitting)
  adc_cali_curve_fitting_config_t cali_cfg = {
      .unit_id = ADC_UNIT_1,
      .chan = ADC_CH,
      .atten = ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali));
}

// Automatyczny light sleep, gdy żadne zadanie nie pracuje.
// Przy podłączonym USB układ nie zasypia (CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION),
// dzięki czemu działają logi i wgrywanie programu.
static void sleep_init(void) {
  vTaskDelay(pdMS_TO_TICKS(USB_DETECT_MS));

  esp_pm_config_t pm_cfg = {
      .max_freq_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
      .min_freq_mhz = CONFIG_XTAL_FREQ,
      .light_sleep_enable = true,
  };
  ESP_ERROR_CHECK(esp_pm_configure(&pm_cfg));

  // Domyślnie IDF odcina GPIO na czas snu. Te wyjścia muszą trzymać stan,
  // inaczej LED-y i buzzer gasłyby przy każdym uśpieniu.
  ESP_ERROR_CHECK(gpio_sleep_sel_dis(LED_YELLOW));
  ESP_ERROR_CHECK(gpio_sleep_sel_dis(LED_GREEN));
  ESP_ERROR_CHECK(gpio_sleep_sel_dis(BUZZER));
}

void app_main(void) {
  digital_pins_init();
  adc_init();
  sleep_init();
  main_task();
}
