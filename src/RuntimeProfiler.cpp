#include "RuntimeProfiler.hpp"

#ifdef ARDUINO
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#define PROF_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
#include <cstdio>
#define PROF_PRINTF(...) std::printf(__VA_ARGS__)
#endif

namespace {
int64_t safeMin(const StatAccumulator& s) {
  return s.min_val == INT64_MAX ? 0 : s.min_val;
}

void printStat(const char* heading, const StatAccumulator& s) {
  PROF_PRINTF("%s\n", heading);
  PROF_PRINTF("   - Min: %lld us | Avg: %.2f us | Max: %lld us\n",
              safeMin(s), s.avg(), s.max_val);
}
} // namespace

RuntimeProfiler::RuntimeProfiler() {
  reset();
}

void RuntimeProfiler::reset() {
  loop_exec_us_.reset();
  loop_interval_us_.reset();
  loop_jitter_us_.reset();
  controller_tick_us_.reset();
  parser_exec_us_.reset();
  gpio_update_us_.reset();
  diag_tx_us_.reset();
  window_iterations_ = 0;
  prev_loop_start_us_ = 0;
}

void RuntimeProfiler::recordLoopStart(int64_t loop_start_us) {
  if (prev_loop_start_us_ > 0) {
    int64_t interval_us = loop_start_us - prev_loop_start_us_;
    loop_interval_us_.record(interval_us);
    int64_t jitter_us =
        interval_us > 20000 ? (interval_us - 20000) : (20000 - interval_us);
    loop_jitter_us_.record(jitter_us);
  }
  prev_loop_start_us_ = loop_start_us;
}

void RuntimeProfiler::resetLoopReference(int64_t timestamp_us) {
  prev_loop_start_us_ = timestamp_us;
}

void RuntimeProfiler::recordControllerTick(int64_t duration_us) {
  controller_tick_us_.record(duration_us);
}

void RuntimeProfiler::recordGpioUpdate(int64_t duration_us) {
  gpio_update_us_.record(duration_us);
}

void RuntimeProfiler::recordParserExec(int64_t duration_us) {
  parser_exec_us_.record(duration_us);
}

void RuntimeProfiler::recordDiagTx(int64_t duration_us) {
  diag_tx_us_.record(duration_us);
}

void RuntimeProfiler::recordLoopExec(int64_t duration_us) {
  loop_exec_us_.record(duration_us);
}

bool RuntimeProfiler::stepWindow() {
  window_iterations_++;
  return (window_iterations_ >= kWindowSize);
}

void RuntimeProfiler::printReport(const TelemetryCounters& rx_counters) {
  PROF_PRINTF("  ATCS RUNTIME PROFILE REPORT (Sample Window: %u iterations)\n",
              window_iterations_);
  printStat("1. Loop Execution Time (CPU work):", loop_exec_us_);
  printStat("2. Loop Interval (Target: 20000 us / 50.0 Hz):", loop_interval_us_);
  printStat("3. Loop Period Jitter (|interval - 20000 us|):", loop_jitter_us_);
  printStat("4. Controller Tick Execution Time (FSM):", controller_tick_us_);
  printStat("5. GPIO Update Execution Time (Actuation):", gpio_update_us_);

  PROF_PRINTF("6. Telemetry Ingestion (Total Bytes: %u | Valid: %u | "
              "Rejected: %u | Overflows: %u):\n",
              rx_counters.rx_bytes_total, rx_counters.valid_packets,
              rx_counters.rejected_packets, rx_counters.overflow_events);
  if (parser_exec_us_.count > 0) {
    PROF_PRINTF("   - Parser Duration (Packets: %u): Min: %lld us | Avg: "
                "%.2f us | Max: %lld us\n",
                parser_exec_us_.count, safeMin(parser_exec_us_),
                parser_exec_us_.avg(), parser_exec_us_.max_val);
  } else {
    PROF_PRINTF("   - Parser: (No packets received in window)\n");
  }

  if (diag_tx_us_.count > 0) {
    PROF_PRINTF("7. Periodic Serial Diagnostics Time (Tx count: %u):\n",
                diag_tx_us_.count);
    PROF_PRINTF("   - Min: %lld us | Avg: %.2f us | Max: %lld us\n",
                safeMin(diag_tx_us_), diag_tx_us_.avg(), diag_tx_us_.max_val);
  }

#ifdef ARDUINO
  uint32_t internal_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  uint32_t internal_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  uint32_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  UBaseType_t stack_high_water_bytes = uxTaskGetStackHighWaterMark(NULL);
  PROF_PRINTF("8. Memory Breakdown:\n");
  PROF_PRINTF("   - Internal SRAM Free:   %u bytes (Watermark: %u bytes)\n",
              internal_free, internal_min);
  PROF_PRINTF("   - External PSRAM Free:   %u bytes\n", psram_free);
  PROF_PRINTF("   - Stack High-Water Mark: %u bytes remaining\n",
              (uint32_t)stack_high_water_bytes);
#else
  PROF_PRINTF("8. Memory Breakdown (Native Host Simulation)\n");
#endif

  loop_exec_us_.reset();
  loop_interval_us_.reset();
  loop_jitter_us_.reset();
  controller_tick_us_.reset();
  parser_exec_us_.reset();
  gpio_update_us_.reset();
  diag_tx_us_.reset();
  window_iterations_ = 0;
}
