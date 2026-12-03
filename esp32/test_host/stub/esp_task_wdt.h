#pragma once
#include <cstdint>
typedef int esp_err_t;
#define ESP_OK 0
typedef struct { uint32_t timeout_ms; uint32_t idle_core_mask; bool trigger_panic; } esp_task_wdt_config_t;
extern int g_wdt_reset, g_wdt_added, g_wdt_timeout;
inline esp_err_t esp_task_wdt_reconfigure(const esp_task_wdt_config_t*c){ g_wdt_timeout=c->timeout_ms; return ESP_OK; }
inline esp_err_t esp_task_wdt_init(const esp_task_wdt_config_t*c){ g_wdt_timeout=c->timeout_ms; return ESP_OK; }
inline esp_err_t esp_task_wdt_add(void*){ g_wdt_added=1; return ESP_OK; }
inline esp_err_t esp_task_wdt_reset(){ g_wdt_reset++; return ESP_OK; }
