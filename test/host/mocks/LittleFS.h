#pragma once
#include "Arduino.h"

// File system in memoria. File implementa le interfacce "custom reader/writer"
// di ArduinoJson (read/readBytes e write), così serializeJson/deserializeJson
// funzionano senza il core Arduino.
class FSMock;

class File {
 public:
  File() {}
  File(FSMock* fs, const std::string& path, bool writing) : fs_(fs), path_(path), writing_(writing) {}
  explicit operator bool() const { return fs_ != nullptr; }
  size_t write(uint8_t c);
  size_t write(const uint8_t* b, size_t n) { size_t k = 0; while (k < n) k += write(b[k]); return n; }
  int read();
  size_t readBytes(char* b, size_t n) { size_t k = 0; int c; while (k < n && (c = read()) >= 0) b[k++] = (char)c; return k; }
  void close() { fs_ = nullptr; }
 private:
  FSMock* fs_ = nullptr;
  std::string path_;
  bool writing_ = false;
  size_t pos_ = 0;
};

struct FSConfigMock { void setAutoFormat(bool) {} };
typedef FSConfigMock LittleFSConfig;
typedef FSConfigMock SPIFFSConfig;

class FSMock {
 public:
  std::map<std::string, std::string> files;
  bool mountOk = true;     // false = partizione non LittleFS (es. SPIFFS del firmware v1)
  int formats = 0;
  void setConfig(const FSConfigMock&) {}
  bool begin() { return mountOk; }
  void end() {}
  bool format() { files.clear(); mountOk = true; formats++; return true; }
  File open(const char* p, const char* mode) {
    bool w = mode[0] == 'w';
    if (w) files[p] = "";
    else if (!files.count(p)) return File();
    return File(this, p, w);
  }
  bool exists(const char* p) { return files.count(p) > 0; }
  bool remove(const char* p) { return files.erase(p) > 0; }
  bool rename(const char* a, const char* b) {
    if (!files.count(a)) return false;
    files[b] = files[a];
    files.erase(a);
    return true;
  }
};

inline size_t File::write(uint8_t c) { if (!fs_ || !writing_) return 0; fs_->files[path_] += (char)c; return 1; }
inline int File::read() {
  if (!fs_) return -1;
  const std::string& s = fs_->files[path_];
  return pos_ < s.size() ? (uint8_t)s[pos_++] : -1;
}

extern FSMock LittleFS;
extern FSMock SPIFFS;
