#ifndef FAKE_ESP_NOW_H
#define FAKE_ESP_NOW_H

#include <cstdint>

typedef int esp_err_t;
#define ESP_OK 0
typedef void (*esp_now_recv_cb_t)(const uint8_t *mac_addr, const uint8_t *data, int data_len);

inline esp_now_recv_cb_t &fakeEspNowCallback()
{
    static esp_now_recv_cb_t callback = nullptr;
    return callback;
}

inline esp_err_t esp_now_init() { return ESP_OK; }
inline esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t callback)
{
    fakeEspNowCallback() = callback;
    return ESP_OK;
}
#endif
