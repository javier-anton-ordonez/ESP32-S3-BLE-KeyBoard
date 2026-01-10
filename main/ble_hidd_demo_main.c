/*
 * SPDX-FileCopyrightText: 2021-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include "esp_bt.h"
#include "esp_log.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include <string.h>

#include "driver/gpio.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_hidd_prf_api.h"
#include "hid_dev.h"

#include "driver/gpio.h"
#include "esp_timer.h"
/**
 * Brief:
 * This example Implemented BLE HID device profile related functions, in which the HID device
 * has 4 Reports (1 is mouse, 2 is keyboard and LED, 3 is Consumer Devices, 4 is Vendor devices).
 * Users can choose different reports according to their own application scenarios.
 * BLE HID profile inheritance and USB HID class.
 */

/**
 * Note:
 * 1. Win10 does not support vendor report , So SUPPORT_REPORT_VENDOR is always set to FALSE, it
 * defines in hidd_le_prf_int.h
 * 2. Update connection parameters are not allowed during iPhone HID encryption, slave turns
 * off the ability to automatically update connection parameters during encryption.
 * 3. After our HID device is connected, the iPhones write 1 to the Report Characteristic
 * Configuration Descriptor, even if the HID encryption is not completed. This should actually be
 * written 1 after the HID encryption is completed. we modify the permissions of the Report
 * Characteristic Configuration Descriptor to `ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE_ENCRYPTED`.
 * if you got `GATT_INSUF_ENCRYPTION` error, please ignore.
 */

#define HID_DEMO_TAG "HID_DEMO"

static uint16_t hid_conn_id = 0;
static bool sec_conn = false;
#define CHAR_DECLARATION_SIZE (sizeof(uint8_t))

static void hidd_event_callback(esp_hidd_cb_event_t event, esp_hidd_cb_param_t *param);

#define HIDD_DEVICE_NAME "Sake"
static uint8_t hidd_service_uuid128[] = {
    /* LSB <--------------------------------------------------------------------------------> MSB */
    // first uuid, 16bit, [12],[13] is the value
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x12, 0x18, 0x00, 0x00,
};

static esp_ble_adv_data_t hidd_adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = true,
    .min_interval = 0x0006, // slave connection min interval, Time = min_interval * 1.25 msec
    .max_interval = 0x0010, // slave connection max interval, Time = max_interval * 1.25 msec
    .appearance = 0x03c0,   // HID Generic,
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(hidd_service_uuid128),
    .p_service_uuid = hidd_service_uuid128,
    .flag = 0x6,
};

static esp_ble_adv_params_t hidd_adv_params = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x30,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    //.peer_addr            =
    //.peer_addr_type       =
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void hidd_event_callback(esp_hidd_cb_event_t event, esp_hidd_cb_param_t *param) {
  switch (event) {
    case ESP_HIDD_EVENT_REG_FINISH: {
      if (param->init_finish.state == ESP_HIDD_INIT_OK) {
        // esp_bd_addr_t rand_addr = {0x04,0x11,0x11,0x11,0x11,0x05};
        esp_ble_gap_set_device_name(HIDD_DEVICE_NAME);
        esp_ble_gap_config_adv_data(&hidd_adv_data);
      }
      break;
    }
    case ESP_BAT_EVENT_REG: {
      break;
    }
    case ESP_HIDD_EVENT_DEINIT_FINISH:
      break;
    case ESP_HIDD_EVENT_BLE_CONNECT: {
      ESP_LOGI(HID_DEMO_TAG, "ESP_HIDD_EVENT_BLE_CONNECT");
      hid_conn_id = param->connect.conn_id;
      break;
    }
    case ESP_HIDD_EVENT_BLE_DISCONNECT: {
      sec_conn = false;
      ESP_LOGI(HID_DEMO_TAG, "ESP_HIDD_EVENT_BLE_DISCONNECT");
      esp_ble_gap_start_advertising(&hidd_adv_params);
      break;
    }
    case ESP_HIDD_EVENT_BLE_VENDOR_REPORT_WRITE_EVT: {
      ESP_LOGI(HID_DEMO_TAG, "%s, ESP_HIDD_EVENT_BLE_VENDOR_REPORT_WRITE_EVT", __func__);
      ESP_LOG_BUFFER_HEX(HID_DEMO_TAG, param->vendor_write.data, param->vendor_write.length);
      break;
    }
    case ESP_HIDD_EVENT_BLE_LED_REPORT_WRITE_EVT: {
      ESP_LOGI(HID_DEMO_TAG, "ESP_HIDD_EVENT_BLE_LED_REPORT_WRITE_EVT");
      ESP_LOG_BUFFER_HEX(HID_DEMO_TAG, param->led_write.data, param->led_write.length);
      break;
    }
    default:
      break;
  }
  return;
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
      esp_ble_gap_start_advertising(&hidd_adv_params);
      break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
      for (int i = 0; i < ESP_BD_ADDR_LEN; i++) {
        ESP_LOGD(HID_DEMO_TAG, "%x:", param->ble_security.ble_req.bd_addr[i]);
      }
      esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
      break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
      esp_bd_addr_t bd_addr;
      memcpy(bd_addr, param->ble_security.auth_cmpl.bd_addr, sizeof(esp_bd_addr_t));
      ESP_LOGI(HID_DEMO_TAG, "remote BD_ADDR: %08x%04x",
               (bd_addr[0] << 24) + (bd_addr[1] << 16) + (bd_addr[2] << 8) + bd_addr[3],
               (bd_addr[4] << 8) + bd_addr[5]);
      ESP_LOGI(HID_DEMO_TAG, "address type = %d", param->ble_security.auth_cmpl.addr_type);
      ESP_LOGI(HID_DEMO_TAG, "pair status = %s",
               param->ble_security.auth_cmpl.success ? "success" : "fail");
      if (param->ble_security.auth_cmpl.success) {
        sec_conn = true;
        ESP_LOGI(HID_DEMO_TAG, "secure connection established.");
      } else {
        ESP_LOGE(HID_DEMO_TAG, "pairing failed, reason = 0x%x",
                 param->ble_security.auth_cmpl.fail_reason);
      }
      break;
    default:
      break;
  }
}

#define ROWS 5
#define COLS 6
#define DELAYMS 50

#define MOD_LCTRL 0x01
#define MOD_LSHIFT 0x02
#define MOD_LALT 0x04
#define MOD_LGUI 0x08
#define MOD_RCTRL 0x10
#define MOD_RSHIFT 0x20
#define MOD_RALT 0x40
#define MOD_RGUI 0x80
#define KEY_FN 0xF0
#define HID_CONSUMER_BRIGHTNESS_INCREMENT 0x006F
#define DOUBLE_TAP_MS 3000

static bool caps_enabled = false;
static uint8_t shift_tap_count = 0;
bool shift_held = false;
uint64_t last_shift_tap = 0;
// Pines de las filas (INPUT_PULLUP)
static const uint8_t rowPins[ROWS] = {1, 2, 42, 41, 40};

// Pines de las columnas (OUTPUT)
static const uint8_t colPins[COLS] = {13, 12, 11, 10, 9, 46};

unsigned long lastDebounceTime[ROWS][COLS] = {0};
static const uint8_t debounceDelay = 5;

bool keyState[ROWS][COLS] = {{false}};
bool lastKeyState[ROWS][COLS] = {{false}};

static const uint8_t keycodes[ROWS][COLS] = {
    {HID_KEY_ESCAPE, HID_KEY_VOLUME_DOWN, HID_KEY_VOLUME_UP, HID_KEY_MUTE, 0, 0},
    {HID_KEY_TAB, HID_KEY_Q, HID_KEY_W, HID_KEY_E, HID_KEY_R, HID_KEY_T},
    {HID_KEY_CAPS_LOCK, HID_KEY_A, HID_KEY_S, HID_KEY_D, HID_KEY_F, HID_KEY_G},
    {0, HID_KEY_Z, HID_KEY_X, HID_KEY_C, HID_KEY_V, HID_KEY_B},
    {0, 0, 0, 0, 0, HID_KEY_SPACEBAR}};

static const uint8_t modifiers[ROWS][COLS] = {{0, 0, 0, 0, 0, 0},
                                              {0, 0, 0, 0, 0, 0},
                                              {MOD_LSHIFT, 0, 0, 0, 0, 0},
                                              {MOD_LCTRL, 0, 0, 0, 0, 0},
                                              {0, KEY_FN, 0, MOD_LGUI, 0, 0}};

/*void handleKeyPress(uint8_t row, uint8_t col) {
  uint8_t key;
  uint8_t mod = modifiers[row][col];
  if (mod == MOD_LCTRL) {
    switch (col) {
      case 1:
        key = HID_KEY_1;
        break;
      case 2:
        key = HID_KEY_2;
        break;
      case 3:
        key = HID_KEY_3;
        break;
      case 4:
        key = HID_KEY_4;
        break;
      case 5:
        key = HID_KEY_5;
        break;
      default:
        key = 0;
    }
  } else if (mod == KEY_FN) {
    switch (col) {
      case 0:
        key = HID_KEY_F1;
        break;
      case 1:
        key = HID_KEY_F2;
        break;
      case 2:
        key = HID_KEY_F3;
        break;
      case 3:
        key = HID_KEY_F4;
        break;
      case 4:
        key = HID_KEY_F5;
        break;
      case 5:
        key = HID_KEY_F6;
        break;
      default:
        key = 0;
    }
  } else {
    key = keycodes[row][col];
  }

  ESP_LOGI(HID_DEMO_TAG, "KEY=%d MOD=0x%02X ROW=%d COL=%d", key, mod, row, col);

  esp_hidd_send_keyboard_value(hid_conn_id, mod, (key != 0) ? &key : NULL, (key != 0) ? 1 : 0);
}*/

void set_up() {
  // Configurar pines de filas como INPUT_PULLUP
  for (int i = 0; i < ROWS; i++) {

    gpio_config_t io_conf = {.pin_bit_mask = 1ULL << rowPins[i],
                             .mode = GPIO_MODE_INPUT,
                             .pull_up_en = GPIO_PULLUP_ENABLE,
                             .pull_down_en = GPIO_PULLDOWN_DISABLE,
                             .intr_type = GPIO_INTR_DISABLE};

    gpio_config(&io_conf);
  }
  // Configurar pines de columnas como OUTPUT y ponerlos en HIGH
  for (int i = 0; i < COLS; i++) {
    gpio_set_direction(colPins[i], GPIO_MODE_OUTPUT);
    gpio_set_level(colPins[i], 1); // HIGH
  }
}

void updateKeys() {
  uint8_t mods = 0;
  uint8_t keys[6] = {0};
  uint8_t key_idx = 0;

  bool fn_pressed = keyState[4][1];
  bool ctrl_pressed = keyState[3][0];
  bool special_used = false;

  if (fn_pressed) {
    if (keyState[1][0]) {
      keys[key_idx++] = HID_KEY_F1;
      special_used = true;
    } else if (keyState[1][1]) {
      keys[key_idx++] = HID_KEY_F2;
      special_used = true;
    } else if (keyState[1][2]) {
      keys[key_idx++] = HID_KEY_F3;
      special_used = true;
    } else if (keyState[1][3]) {
      keys[key_idx++] = HID_KEY_F4;
      special_used = true;
    } else if (keyState[1][4]) {
      keys[key_idx++] = HID_KEY_F5;
      special_used = true;
    } else if (keyState[1][5]) {
      keys[key_idx++] = HID_KEY_F6;
      special_used = true;
    }
  } else if (ctrl_pressed) {
    if (keyState[1][1]) {
      keys[key_idx++] = HID_KEY_1;
      special_used = true;
    } else if (keyState[1][2]) {
      keys[key_idx++] = HID_KEY_2;
      special_used = true;
    } else if (keyState[1][3]) {
      keys[key_idx++] = HID_KEY_3;
      special_used = true;
    } else if (keyState[1][4]) {
      keys[key_idx++] = HID_KEY_4;
      special_used = true;
    } else if (keyState[1][5]) {
      keys[key_idx++] = HID_KEY_5;
      special_used = true;
    }
  }
  if (caps_enabled) {
      mods |= MOD_LSHIFT;
  }

  // Shift físico SOLO si no hay caps
  if (shift_held && !caps_enabled) {
      mods |= MOD_LSHIFT;
  }
  for (uint8_t r = 0; r < ROWS; r++) {
    for (uint8_t c = 0; c < COLS; c++) {                                    

      if (!keyState[r][c])
        continue;

      uint8_t mod = modifiers[r][c];
      uint8_t key = keycodes[r][c];

      /* Ignorar FN completamente */
      if (mod == KEY_FN)
        continue;

      /* Si FN ya se usó, no mandar la tecla base */
      if ((fn_pressed || ctrl_pressed) && special_used)
        continue;

      /* Modificadores */
      if (mod != 0 && mod != KEY_FN && mod != MOD_LSHIFT ) {  // ignorar si mod son teclas especiales
        mods |= mod;
      }

      /* Teclas normales */
      if (key != 0 && key_idx < 6) {
        keys[key_idx++] = key;
      }
    }
  }
  
  esp_hidd_send_keyboard_value(hid_conn_id, mods, keys, key_idx);
}

void handleKeyPress(uint8_t row, uint8_t col) {
  keyState[row][col] = true;
  
  updateKeys();
}

void handleKeyRelease(uint8_t row, uint8_t col) {
  keyState[row][col] = false;
  updateKeys();
}

void handleShiftPress(uint8_t row, uint8_t col)
{
    uint64_t now = esp_timer_get_time() / 1000;

    if (now - last_shift_tap < 300) {
        shift_tap_count++;
    } else {
        shift_tap_count = 1;
    }

    last_shift_tap = now;

    if (shift_tap_count == 2) {
        caps_enabled = !caps_enabled;   // TOGGLE Caps
        shift_tap_count = 0;
        shift_held = false;             // NO mandar shift
        return;
    }

    // Pulsación normal → Shift físico
    shift_held = true;
}
void handleShiftRelease(uint8_t row, uint8_t col)
{
    shift_held = false;
    updateKeys();
}

void hid_teclado(void *pvParameters)
{
    set_up();

    while (1) {

        for (int col = 0; col < COLS; col++) {

            // Activar columna
            gpio_set_level(colPins[col], 0);

            for (int row = 0; row < ROWS; row++) {

                // Leer tecla (activo en LOW)
                bool reading = !gpio_get_level(rowPins[row]);
                uint64_t now = esp_timer_get_time() / 1000; // ms

                // Debounce: cambio detectado
                if (reading != lastKeyState[row][col]) {
                    lastDebounceTime[row][col] = now;
                }

                // Si pasó el tiempo de debounce
                if ((now - lastDebounceTime[row][col]) > debounceDelay) {
                    // FLANCO: estado cambia realmente
                    if (reading != keyState[row][col]) {
                        keyState[row][col] = reading;

                        if (reading) {
                            if (row == 2 && col == 0) {
                                handleShiftPress(row, col);
                            }else {
                                handleKeyPress(row, col);
                            }
                        } else {
                            if (row == 2 && col == 0) {
                                handleShiftRelease(row, col);
                            }else {
                                handleKeyRelease(row, col);
                            }
                        }
                    }
                }

                lastKeyState[row][col] = reading;
            }

            // Desactivar columna
            gpio_set_level(colPins[col], 1);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}


void app_main(void) {
  esp_err_t ret;

  // Initialize NVS.
  ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

  esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  ret = esp_bt_controller_init(&bt_cfg);
  if (ret) {
    ESP_LOGE(HID_DEMO_TAG, "%s initialize controller failed", __func__);
    return;
  }

  ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
  if (ret) {
    ESP_LOGE(HID_DEMO_TAG, "%s enable controller failed", __func__);
    return;
  }

  esp_bluedroid_config_t cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
  ret = esp_bluedroid_init_with_cfg(&cfg);
  if (ret) {
    ESP_LOGE(HID_DEMO_TAG, "%s init bluedroid failed", __func__);
    return;
  }

  ret = esp_bluedroid_enable();
  if (ret) {
    ESP_LOGE(HID_DEMO_TAG, "%s init bluedroid failed", __func__);
    return;
  }

  if ((ret = esp_hidd_profile_init()) != ESP_OK) {
    ESP_LOGE(HID_DEMO_TAG, "%s init bluedroid failed", __func__);
  }

  /// register the callback function to the gap module
  esp_ble_gap_register_callback(gap_event_handler);
  esp_hidd_register_callbacks(hidd_event_callback);

  /* set the security iocap & auth_req & key size & init key response key parameters to the stack*/
  esp_ble_auth_req_t auth_req = ESP_LE_AUTH_BOND; // bonding with peer device after authentication
  esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;       // set the IO capability to No output No input
  uint8_t key_size = 16;                          // the key size should be 7~16 bytes
  uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
  /* If your BLE device act as a Slave, the init_key means you hope which types of key of the master
  should distribute to you, and the response key means which key you can distribute to the Master;
  If your BLE device act as a master, the response key means you hope which types of key of the
  slave should distribute to you, and the init key means which key you can distribute to the slave.
*/
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));

  xTaskCreate(&hid_teclado, "hid_task", 2048, NULL, 5, NULL);
}
