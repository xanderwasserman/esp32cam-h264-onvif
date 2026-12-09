#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <string>
struct String : std::string {
  String() {}
  String(const char *s) : std::string(s) {}
  String(const std::string &s) : std::string(s) {}
  String operator+(const String &o) const { return String(std::string(*this) + std::string(o)); }
  String operator+(const char *o) const { return String(std::string(*this) + o); }
};
extern uint32_t g_millis;
inline uint32_t millis() { return g_millis; }
inline uint32_t getCpuFrequencyMhz() { return 240; }
inline void *ps_calloc(size_t n, size_t s) { return calloc(n, s); }
inline void *ps_malloc(size_t n) { return malloc(n); }
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
#define vTaskDelay(x)
#define pdMS_TO_TICKS(x) (x)
#define IRAM_ATTR
#define DRAM_ATTR
