#pragma once
#include <stdint.h>
#include <stddef.h>
struct esp_ble_auth_cmpl_t { bool success; };
constexpr int ESP_BLE_SEC_ENCRYPT_MITM=1,ESP_LE_AUTH_REQ_SC_MITM_BOND=2,
 ESP_IO_CAP_OUT=3,ESP_BLE_ENC_KEY_MASK=4,ESP_BLE_ID_KEY_MASK=8,
 ESP_BLE_SM_SET_STATIC_PASSKEY=9,ESP_GATT_PERM_WRITE_ENC_MITM=10,ESP_OK=0;
inline int esp_ble_gap_set_security_param(int,void*,size_t) { return ESP_OK; }
