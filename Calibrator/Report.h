#pragma once
// One-line JSON results for the GUI, next to the normal text: every line that
// starts with '@' is {"t":"<type>", ...}. See gui/README.md for the list.

#include <Arduino.h>

class Report {
public:
  explicit Report(const char* type) { Serial.print(F("@{\"t\":\"")); Serial.print(type); Serial.print('"'); }
  ~Report() { Serial.println('}'); }
  Report& f(const char* k, float v, int digits = 4) {
    key(k);
    if (isnan(v) || isinf(v)) Serial.print(F("null")); else Serial.print(v, digits);
    return *this;
  }
  Report& i(const char* k, long v)        { key(k); Serial.print(v); return *this; }
  Report& u(const char* k, uint32_t v)    { key(k); Serial.print(v); return *this; }
  Report& b(const char* k, bool v)        { key(k); Serial.print(v ? F("true") : F("false")); return *this; }
  Report& s(const char* k, const char* v) { key(k); Serial.print('"'); Serial.print(v); Serial.print('"'); return *this; }
private:
  void key(const char* k) { Serial.print(F(",\"")); Serial.print(k); Serial.print(F("\":")); }
};

// Every command the GUI waits for ends with one of these.
inline void reportDone(const char* cmd, bool ok) { Report("done").s("cmd", cmd).b("ok", ok); }
