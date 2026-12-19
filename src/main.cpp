#include <Arduino.h>
#include <esp_system.h>
#ifdef ATCS_ENABLE_PROFILER
#include <esp_timer.h>
#include "RuntimeProfiler.hpp"
#endif

#include "BoardConfig.hpp"
#include "SignalOutputs.hpp"
#include "TelemetryParser.hpp"
#include "TelemetryReceiver.hpp"
#include "TrafficController.hpp"

TrafficController controller;
SignalOutputs signal_outputs;
TelemetryReceiver telemetry_receiver;
#ifdef ATCS_ENABLE_PROFILER
RuntimeProfiler profiler;
#endif

unsigned long last_telemetry_tx_ms = 0;

void setup() {
  Serial.begin(BoardConfig::UART_BAUD_RATE);
  delay(1500);

  controller.applyTimingProfile(PROFILE_URBAN_ARTERIAL);
  controller.setModeratoEnabled(true, 10.0f);
  signal_outputs.setupPins();
}

void loop() {
#ifdef ATCS_ENABLE_PROFILER
  int64_t loop_start_us = esp_timer_get_time();
  profiler.recordLoopStart(loop_start_us);
#endif

  telemetry_receiver.process(
      Serial,
      [](const ParsedTelemetry &pkt) {
        if (pkt.profile_cmd >= 0) {
          controller.applyTimingProfile(static_cast<IRC93TimingProfile>(pkt.profile_cmd));
        }
        if (pkt.topology_cmd >= 0) {
          controller.setTopology(static_cast<IntersectionTopology>(pkt.topology_cmd));
        }
        if (pkt.moderato_cmd >= 0) {
          controller.setModeratoEnabled(pkt.moderato_cmd == 1, 10.0f);
        }
        if (pkt.regime_override_cmd >= -1) {
          controller.setRegimeOverride(pkt.regime_override_cmd);
        }
        controller.updateApproach(pkt.approach, pkt.q_count, pkt.d_tail_m,
                                  pkt.p_pcu, pkt.is_valid, pkt.inflow_pcu);
      }
#ifdef ATCS_ENABLE_PROFILER
      ,
      [](int64_t parse_us) { profiler.recordParserExec(parse_us); }
#endif
  );

#ifdef ATCS_ENABLE_PROFILER
  int64_t t_tick_start = esp_timer_get_time();
#endif
  controller.tick();
#ifdef ATCS_ENABLE_PROFILER
  profiler.recordControllerTick(esp_timer_get_time() - t_tick_start);
  int64_t t_gpio_start = esp_timer_get_time();
#endif
  signal_outputs.applyState(controller.getState());
#ifdef ATCS_ENABLE_PROFILER
  profiler.recordGpioUpdate(esp_timer_get_time() - t_gpio_start);
#endif

  if (millis() - last_telemetry_tx_ms >= 500) {
    last_telemetry_tx_ms = millis();
#ifdef ATCS_ENABLE_PROFILER
    int64_t t_diag_start = esp_timer_get_time();
#endif

    ApproachState n = controller.getApproachState('N');
    ApproachState s = controller.getApproachState('S');
    ApproachState e = controller.getApproachState('E');
    ApproachState w = controller.getApproachState('W');

    Serial.printf("{\"state\":\"%s\",\"rem\":%.1f,\"alloc\":%.1f,\"regime\":\"%s\","
                  "\"profile\":\"%s\",\"Q\":[%d,%d,%d,%d],\"PCU\":[%.1f,%.1f,%.1f,%.1f]}\n",
                  controller.getStateName(), controller.getRemainingTime(),
                  controller.getAllocatedGreen(), controller.getRegimeName(),
                  controller.getProfileName(), n.q_count, s.q_count,
                  e.q_count, w.q_count, n.p_pcu, s.p_pcu, e.p_pcu, w.p_pcu);

#ifdef ATCS_ENABLE_PROFILER
    profiler.recordDiagTx(esp_timer_get_time() - t_diag_start);
#endif
  }

#ifdef ATCS_ENABLE_PROFILER
  profiler.recordLoopExec(esp_timer_get_time() - loop_start_us);
  if (profiler.stepWindow()) {
    profiler.printReport(telemetry_receiver.getCounters());
    profiler.resetLoopReference(esp_timer_get_time());
  }
#endif

  delay(20);
}
