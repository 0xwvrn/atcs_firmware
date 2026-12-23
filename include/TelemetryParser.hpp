#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

#ifndef ARDUINO
#include <cmath>
using std::isfinite;
#endif

// Structured telemetry packet container (Canonical Schema v1)
struct ParsedTelemetry {
  int protocol_version;       // Schema version ("v"), must be 1 (defaults to 1 if omitted)
  char approach;              // 'N', 'S', 'E', 'W'
  int q_count;                // Valid vehicle queue count (>= 0)
  float d_tail_m;             // Validated metric distance to queue tail in meters (>= 0.0)
  float p_pcu;                // Stopline-connected queue Passenger Car Unit demand (>= 0.0)
  float pcu_upstream;         // Stationary upstream cluster PCU (>= 0.0)
  float inflow_pcu;           // Approaching physical upstream demand PCU (>= 0.0)
  float arrival_rate_pcu_s;   // Rolling-window unique vehicle arrival rate in PCU/s (>= 0.0)
  bool is_calibrated;         // True only when calibration status is VALID
  bool is_fresh;              // True only when camera stream is fresh and not frozen
  bool is_valid;              // Strict pipeline observation validity gate (valid && fresh)
  int32_t seq;                // Packet sequence counter (0..2147483647)
  int8_t profile_cmd;         // -1: unchanged, 0: BASELINE_45S, 1: URBAN_ARTERIAL, 2: HEAVY_METRO
  int8_t topology_cmd;        // -1: unchanged, 0: STANDARD_4WAY, 1: T_3WAY_NS_E, 2: T_3WAY_EW_N, 3: DOUBLE_CYCLE
  int8_t congestion_cmd;        // -1: unchanged, 0: disable, 1: enable
  int8_t regime_override_cmd; // -2: unchanged, -1: AUTO, 0: DELAY_MIN, 1: CONGESTION, 2: BALANCED
};

// Zero-allocation, single-pass length-bounded JSON parser for ATCS Canonical Schema v1.
// Intentional restricted subset: flat object only (no nested objects/arrays), no string escapes,
// non-negative traffic floats/ints, and well-formed unknown keys permitted for forward compatibility.
class TelemetryParser {
 public:
  // Matches BoardConfig::SERIAL_BUF_SIZE - 1 (511 JSON payload bytes + 1 newline/NUL byte = 512 bytes)
  static const size_t kMaxTelemetryLength = 511;
  static const int kSupportedProtocolVersion = 1;

  static bool parse(const char* buffer, size_t length, ParsedTelemetry &out) {
    if (!buffer || length < 7 || length > kMaxTelemetryLength) return false;
    for (size_t i = 0; i < length; ++i) {
      if (buffer[i] == '\0') return false;
    }

    char buf[kMaxTelemetryLength + 1];
    memcpy(buf, buffer, length);
    buf[length] = '\0';

    size_t start = 0;
    while (start < length && isJsonSpace(buf[start])) start++;
    if (start >= length || buf[start] != '{') return false;

    size_t end = length - 1;
    while (end > start && isJsonSpace(buf[end])) end--;
    if (buf[end] != '}') return false;

    size_t pos = start + 1;
    while (pos < end && isJsonSpace(buf[pos])) pos++;
    if (pos == end) return false;

    const char* key_ptrs[32];
    size_t key_lens[32];
    size_t key_count = 0;

    int proto_ver = kSupportedProtocolVersion;
    char leg = '\0';
    bool has_approach = false, has_leg = false;
    bool has_valid = false, valid = false;
    bool has_q = false;
    int q_val = 0;
    bool has_pcu = false;
    float pcu_val = 0.0f;
    bool has_d_tail = false, has_d_alias = false;
    float d_tail = 0.0f;
    float pcu_up_val = 0.0f;
    float inflow_val = 0.0f;
    float arr_rate_val = 0.0f;
    bool has_cal = false, calibrated = false;
    bool has_fresh = false, fresh = false;
    int32_t seq_val = 0;
    int8_t profile_cmd = -1;
    int8_t topology_cmd = -1;
    int8_t congestion_cmd = -1;
    int8_t regime_override_cmd = -2;

    while (pos < end) {
      if (buf[pos] != '\"') return false;
      size_t k_start = pos + 1;
      size_t k_end = k_start;
      while (k_end < end && buf[k_end] != '\"') {
        if (buf[k_end] == '\\' || (unsigned char)buf[k_end] < 0x20) return false;
        k_end++;
      }
      if (k_end >= end || k_end == k_start) return false;
      size_t k_len = k_end - k_start;
      const char* k_ptr = buf + k_start;

      for (size_t i = 0; i < key_count; ++i) {
        if (key_lens[i] == k_len && strncmp(key_ptrs[i], k_ptr, k_len) == 0) return false;
      }
      if (key_count >= 32) return false;
      key_ptrs[key_count] = k_ptr;
      key_lens[key_count] = k_len;
      key_count++;

      pos = k_end + 1;
      while (pos < end && isJsonSpace(buf[pos])) pos++;
      if (pos >= end || buf[pos] != ':') return false;
      pos++;
      while (pos < end && isJsonSpace(buf[pos])) pos++;
      if (pos >= end) return false;

      size_t val_start = pos;
      if (!scanJsonValue(buf, pos, end)) return false;
      const char* val_ptr = buf + val_start;
      size_t val_len = pos - val_start;

      if (keyEquals(k_ptr, k_len, "v")) {
        if (!parseIntVal(val_ptr, val_len, proto_ver) || proto_ver != kSupportedProtocolVersion) return false;
      } else if (keyEquals(k_ptr, k_len, "approach")) {
        if (has_leg || !parseApproachVal(val_ptr, val_len, leg)) return false;
        has_approach = true;
      } else if (keyEquals(k_ptr, k_len, "leg")) {
        if (has_approach || !parseApproachVal(val_ptr, val_len, leg)) return false;
        has_leg = true;
      } else if (keyEquals(k_ptr, k_len, "valid")) {
        if (!parseBoolVal(val_ptr, val_len, valid)) return false;
        has_valid = true;
      } else if (keyEquals(k_ptr, k_len, "Q")) {
        if (!parseIntVal(val_ptr, val_len, q_val)) return false;
        has_q = true;
      } else if (keyEquals(k_ptr, k_len, "PCU")) {
        if (!parseFloatVal(val_ptr, val_len, pcu_val)) return false;
        has_pcu = true;
      } else if (keyEquals(k_ptr, k_len, "D_tail_m")) {
        if (has_d_alias || !parseFloatVal(val_ptr, val_len, d_tail)) return false;
        has_d_tail = true;
      } else if (keyEquals(k_ptr, k_len, "d_tail")) {
        if (has_d_tail || !parseFloatVal(val_ptr, val_len, d_tail)) return false;
        has_d_alias = true;
      } else if (keyEquals(k_ptr, k_len, "pcu_upstream")) {
        if (!parseFloatVal(val_ptr, val_len, pcu_up_val)) return false;
      } else if (keyEquals(k_ptr, k_len, "inflow_pcu")) {
        if (!parseFloatVal(val_ptr, val_len, inflow_val)) return false;
      } else if (keyEquals(k_ptr, k_len, "arrival_rate_pcu_s")) {
        if (!parseFloatVal(val_ptr, val_len, arr_rate_val) || arr_rate_val > 50.0f) return false;
      } else if (keyEquals(k_ptr, k_len, "calibrated")) {
        if (!parseBoolVal(val_ptr, val_len, calibrated)) return false;
        has_cal = true;
      } else if (keyEquals(k_ptr, k_len, "fresh")) {
        if (!parseBoolVal(val_ptr, val_len, fresh)) return false;
        has_fresh = true;
      } else if (keyEquals(k_ptr, k_len, "seq")) {
        if (!parseIntVal(val_ptr, val_len, seq_val, INT32_MAX)) return false;
      } else if (keyEquals(k_ptr, k_len, "profile")) {
        if (!parseProfileCmdVal(val_ptr, val_len, profile_cmd)) return false;
      } else if (keyEquals(k_ptr, k_len, "topology")) {
        if (!parseTopologyCmdVal(val_ptr, val_len, topology_cmd)) return false;
      } else if (keyEquals(k_ptr, k_len, "congestion")) {
        bool mod_val = false;
        if (!parseBoolVal(val_ptr, val_len, mod_val)) return false;
        congestion_cmd = mod_val ? 1 : 0;
      } else if (keyEquals(k_ptr, k_len, "regime_override")) {
        if (!parseRegimeOverrideCmdVal(val_ptr, val_len, regime_override_cmd)) return false;
      }

      while (pos < end && isJsonSpace(buf[pos])) pos++;
      if (pos == end) break;
      if (buf[pos] != ',') return false;
      pos++;
      while (pos < end && isJsonSpace(buf[pos])) pos++;
      if (pos == end) return false;
    }

    if ((!has_approach && !has_leg) || !has_valid || !has_q || !has_pcu) return false;

    if (!has_cal) calibrated = valid;
    if (!has_fresh) fresh = valid;
    bool effective_valid = valid && fresh;

    out.protocol_version = proto_ver;
    out.approach = leg;
    out.q_count = effective_valid ? q_val : 0;
    out.d_tail_m = (effective_valid && calibrated) ? d_tail : 0.0f;
    out.p_pcu = effective_valid ? pcu_val : 0.0f;
    out.pcu_upstream = (effective_valid && calibrated) ? pcu_up_val : 0.0f;
    out.inflow_pcu = (effective_valid && calibrated) ? inflow_val : 0.0f;
    out.arrival_rate_pcu_s = (effective_valid && calibrated) ? arr_rate_val : 0.0f;
    out.is_calibrated = calibrated;
    out.is_fresh = fresh;
    out.is_valid = effective_valid;
    out.seq = seq_val;
    out.profile_cmd = profile_cmd;
    out.topology_cmd = topology_cmd;
    out.congestion_cmd = congestion_cmd;
    out.regime_override_cmd = regime_override_cmd;
    return true;
  }

 private:
  static bool isJsonSpace(char c) {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r';
  }

  static bool keyEquals(const char* k_ptr, size_t k_len, const char* literal) {
    return strlen(literal) == k_len && strncmp(k_ptr, literal, k_len) == 0;
  }

  static bool scanJsonValue(const char* buf, size_t &pos, size_t end) {
    if (buf[pos] == '\"') {
      pos++;
      while (pos < end && buf[pos] != '\"') {
        if (buf[pos] == '\\' || (unsigned char)buf[pos] < 0x20) return false;
        pos++;
      }
      if (pos >= end) return false;
      pos++;
      return true;
    }
    if (strncmp(buf + pos, "true", 4) == 0) { pos += 4; return true; }
    if (strncmp(buf + pos, "false", 5) == 0) { pos += 5; return true; }
    if (strncmp(buf + pos, "null", 4) == 0) { pos += 4; return true; }
    if (!isdigit((unsigned char)buf[pos]) && buf[pos] != '-') return false;

    if (buf[pos] == '-') {
      pos++;
      if (pos >= end || !isdigit((unsigned char)buf[pos])) return false;
    }
    if (buf[pos] == '0' && pos + 1 < end &&
        (buf[pos + 1] == 'x' || buf[pos + 1] == 'X' || isdigit((unsigned char)buf[pos + 1]))) {
      return false;
    }
    while (pos < end && isdigit((unsigned char)buf[pos])) pos++;
    if (pos < end && buf[pos] == '.') {
      pos++;
      if (pos >= end || !isdigit((unsigned char)buf[pos])) return false;
      while (pos < end && isdigit((unsigned char)buf[pos])) pos++;
    }
    if (pos < end && (buf[pos] == 'e' || buf[pos] == 'E')) {
      pos++;
      if (pos < end && (buf[pos] == '+' || buf[pos] == '-')) pos++;
      if (pos >= end || !isdigit((unsigned char)buf[pos])) return false;
      while (pos < end && isdigit((unsigned char)buf[pos])) pos++;
    }
    return true;
  }

  static bool parseApproachVal(const char* val, size_t len, char &leg_out) {
    if (len != 3 || val[0] != '\"' || val[2] != '\"') return false;
    char leg = val[1];
    if (leg != 'N' && leg != 'S' && leg != 'E' && leg != 'W') return false;
    leg_out = leg;
    return true;
  }

  static bool parseBoolVal(const char* val, size_t len, bool &bool_out) {
    if (len == 4 && strncmp(val, "true", 4) == 0) { bool_out = true; return true; }
    if (len == 5 && strncmp(val, "false", 5) == 0) { bool_out = false; return true; }
    return false;
  }

  template <typename TInt>
  static bool parseIntVal(const char* val, size_t len, TInt &int_out, int32_t max_val = 500) {
    if (len == 0) return false;
    int32_t acc = 0;
    for (size_t i = 0; i < len; ++i) {
      if (!isdigit((unsigned char)val[i])) return false;
      int32_t digit = val[i] - '0';
      if (acc > (max_val - digit) / 10) return false;
      acc = acc * 10 + digit;
    }
    int_out = static_cast<TInt>(acc);
    return true;
  }

  static bool parseFloatVal(const char* val, size_t len, float &float_out) {
    if (len == 0 || !isdigit((unsigned char)val[0])) return false;
    char* endptr = nullptr;
    float parsed = strtof(val, &endptr);
    if ((size_t)(endptr - val) != len) return false;
    if (!isfinite(parsed) || parsed < 0.0f || parsed > 2000.0f) return false;
    float_out = parsed;
    return true;
  }

  static bool extractStringTok(const char* val, size_t len, char* out_tok, size_t max_len) {
    if (len < 3 || val[0] != '\"' || val[len - 1] != '\"') return false;
    size_t tok_len = len - 2;
    if (tok_len >= max_len) return false;
    memcpy(out_tok, val + 1, tok_len);
    out_tok[tok_len] = '\0';
    return true;
  }

  static bool parseProfileCmdVal(const char* val, size_t len, int8_t &cmd_out) {
    char tok[32];
    if (!extractStringTok(val, len, tok, sizeof(tok))) return false;
    if (strcmp(tok, "BASELINE_45S") == 0 || strcmp(tok, "BASELINE") == 0) { cmd_out = 0; return true; }
    if (strcmp(tok, "URBAN_ARTERIAL") == 0) { cmd_out = 1; return true; }
    if (strcmp(tok, "HEAVY_METRO") == 0) { cmd_out = 2; return true; }
    return false;
  }

  static bool parseTopologyCmdVal(const char* val, size_t len, int8_t &cmd_out) {
    char tok[32];
    if (!extractStringTok(val, len, tok, sizeof(tok))) return false;
    if (strcmp(tok, "STANDARD_4WAY") == 0) { cmd_out = 0; return true; }
    if (strcmp(tok, "T_JUNCTION_3WAY_NS_E") == 0) { cmd_out = 1; return true; }
    if (strcmp(tok, "T_JUNCTION_3WAY_EW_N") == 0) { cmd_out = 2; return true; }
    if (strcmp(tok, "DOUBLE_CYCLE_NS_E_NS_W") == 0) { cmd_out = 3; return true; }
    return false;
  }

  static bool parseRegimeOverrideCmdVal(const char* val, size_t len, int8_t &cmd_out) {
    char tok[32];
    if (!extractStringTok(val, len, tok, sizeof(tok))) return false;
    if (strcmp(tok, "AUTO") == 0) { cmd_out = -1; return true; }
    if (strcmp(tok, "DELAY_MINIMUM") == 0) { cmd_out = 0; return true; }
    if (strcmp(tok, "CONGESTION_CONTROL") == 0) { cmd_out = 1; return true; }
    if (strcmp(tok, "BALANCED_CONTROL") == 0) { cmd_out = 2; return true; }
    return false;
  }
};
