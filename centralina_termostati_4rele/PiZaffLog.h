/*
 * PiZaff - log eventi in RAM e piccolo scrittore JSON, comuni a termostato e
 * centralina. Copyright (C) 2026 Pietro Zaffarano - GPL v3 o successiva.
 *
 * ATTENZIONE: questo file esiste identico in entrambe le cartelle degli
 * sketch (l'IDE Arduino non condivide file tra sketch). Se lo modifichi,
 * copialo anche nell'altra: i test (make -C test/host test) lo controllano.
 *
 * Il log è un buffer circolare in RAM: si svuota a ogni riavvio. Il motivo
 * dell'ultimo riavvio resta comunque visibile (campo "reset").
 */
#pragma once

#include <Arduino.h>
#include <time.h>
#include <stdarg.h>

#ifndef PZ_LOG_LINES
#define PZ_LOG_LINES 40
#endif
#define PZ_LOG_MSG 76

struct PzLogLine {
  uint32_t up;              // secondi dall'avvio
  time_t   at;              // ora reale (0 = orologio non ancora sincronizzato)
  char     msg[PZ_LOG_MSG];
};

static PzLogLine pzLog[PZ_LOG_LINES];
static uint16_t  pzLogHead  = 0;   // prossima riga da scrivere
static uint16_t  pzLogCount = 0;
static uint32_t  pzLogTotal = 0;   // righe scritte dall'avvio (anche quelle uscite dal buffer)

// Ora reale valida solo dopo la sincronizzazione NTP (anno > 2020).
static inline time_t pzNow() {
  time_t t = time(nullptr);
  return t > 1600000000 ? t : 0;
}

void logEvent(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void logEvent(const char* fmt, ...) {
  PzLogLine& l = pzLog[pzLogHead];
  l.up = millis() / 1000UL;
  l.at = pzNow();
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(l.msg, sizeof(l.msg), fmt, ap);
  va_end(ap);
  pzLogHead = (pzLogHead + 1) % PZ_LOG_LINES;
  if (pzLogCount < PZ_LOG_LINES) pzLogCount++;
  pzLogTotal++;
  Serial.printf("[%lu] %s\n", (unsigned long)l.up, l.msg);
}

// "3g 04:05:06" oppure "04:05:06"
static void pzFmtUptime(uint32_t s, char* b, size_t n) {
  uint32_t d = s / 86400UL; s %= 86400UL;
  if (d) snprintf(b, n, "%lug %02lu:%02lu:%02lu", (unsigned long)d,
                  (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
  else   snprintf(b, n, "%02lu:%02lu:%02lu",
                  (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60));
}

// Scrive il log in testo semplice, dalla riga più vecchia alla più recente.
// Ogni riga: "12/12 21:04:05  messaggio" se l'ora è nota, altrimenti
// "+00:01:23  messaggio" (tempo dall'avvio). Restituisce i byte scritti.
size_t logDump(char* out, size_t n) {
  size_t len = 0;
  out[0] = '\0';
  uint16_t start = (pzLogHead + PZ_LOG_LINES - pzLogCount) % PZ_LOG_LINES;
  for (uint16_t k = 0; k < pzLogCount; k++) {
    const PzLogLine& l = pzLog[(start + k) % PZ_LOG_LINES];
    char ts[20];
    if (l.at) {
      struct tm tmv;
      localtime_r(&l.at, &tmv);
      strftime(ts, sizeof(ts), "%d/%m %H:%M:%S", &tmv);
    } else {
      ts[0] = '+';
      pzFmtUptime(l.up, ts + 1, sizeof(ts) - 1);
    }
    int w = snprintf(out + len, n - len, "%s  %s\n", ts, l.msg);
    if (w < 0 || (size_t)w >= n - len) break;   // buffer pieno: tronca alla riga intera
    len += (size_t)w;
  }
  return len;
}

static const size_t PZ_LOG_DUMP_SIZE = PZ_LOG_LINES * (PZ_LOG_MSG + 24) + 1;

// ---------------------------------------------------------------------------
// Scrittore JSON minimale su buffer fisso: virgole automatiche e stringhe
// sempre "escapate" (SSID e payload possono contenere caratteri qualsiasi).
// ---------------------------------------------------------------------------
class JsonW {
 public:
  JsonW(char* b, size_t n) : b_(b), n_(n) { b_[0] = '\0'; }
  JsonW& obj()  { sep(); put('{'); first_ = true; return *this; }
  JsonW& endObj() { put('}'); first_ = false; return *this; }
  JsonW& arr()  { sep(); put('['); first_ = true; return *this; }
  JsonW& endArr() { put(']'); first_ = false; return *this; }
  JsonW& key(const char* k) { sep(); str_(k); put(':'); first_ = true; return *this; }
  JsonW& str(const char* s) { sep(); str_(s); return *this; }
  JsonW& num(float v, uint8_t dec) {
    sep();
    if (isnan(v) || isinf(v)) { raw_("null"); return *this; }
    char t[20]; dtostrf(v, 0, dec, t); raw_(t); return *this;
  }
  JsonW& integer(long v) { sep(); char t[16]; snprintf(t, sizeof(t), "%ld", v); raw_(t); return *this; }
  JsonW& boolean(bool v) { sep(); raw_(v ? "true" : "false"); return *this; }
  JsonW& null() { sep(); raw_("null"); return *this; }
  bool ok() const { return !over_; }
  const char* c_str() const { return b_; }
 private:
  char* b_; size_t n_; size_t len_ = 0; bool first_ = true; bool over_ = false;
  void put(char c) { if (len_ + 1 < n_) { b_[len_++] = c; b_[len_] = '\0'; } else over_ = true; }
  void raw_(const char* s) { while (*s) put(*s++); }
  void sep() { if (!first_) put(','); first_ = false; }
  void str_(const char* s) {
    put('"');
    for (; *s; ++s) {
      unsigned char c = (unsigned char)*s;
      if (c == '"' || c == '\\') { put('\\'); put((char)c); }
      else if (c < 0x20) { char t[8]; snprintf(t, sizeof(t), "\\u%04x", c); raw_(t); }
      else put((char)c);
    }
    put('"');
  }
};
