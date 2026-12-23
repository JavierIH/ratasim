// The Arduino core's String, on the host's std::string.
#pragma once
#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>

class String {
 public:
  String(const char *s = "") : s_(s ? s : "") {}
  String(const std::string &s) : s_(s) {}
  explicit String(char c) : s_(1, c) {}
  explicit String(int v, int base = 10) { number(v, base); }
  explicit String(unsigned v, int base = 10) { number(v, base); }
  explicit String(long v, int base = 10) { number(v, base); }
  explicit String(unsigned long v, int base = 10) { number((long long)v, base); }
  explicit String(double v, int digits = 2) {
    char b[64];
    snprintf(b, sizeof(b), "%.*f", digits, v);
    s_ = b;
  }
  const char *c_str() const { return s_.c_str(); }
  unsigned length() const { return (unsigned)s_.size(); }
  bool isEmpty() const { return s_.empty(); }
  void reserve(unsigned n) { s_.reserve(n); }
  char charAt(unsigned i) const { return i < s_.size() ? s_[i] : 0; }
  void setCharAt(unsigned i, char c) { if (i < s_.size()) s_[i] = c; }
  char operator[](unsigned i) const { return charAt(i); }
  char &operator[](unsigned i) { return s_[i]; }
  bool concat(const String &o) { s_ += o.s_; return true; }
  bool concat(const char *o) { s_ += o ? o : ""; return true; }
  template <typename T> bool concat(T v) { return concat(String(v)); }
  template <typename T> String &operator+=(const T &v) { concat(v); return *this; }
  bool operator==(const String &o) const { return s_ == o.s_; }
  bool operator==(const char *o) const { return s_ == (o ? o : ""); }
  bool operator!=(const String &o) const { return s_ != o.s_; }
  bool operator!=(const char *o) const { return !(*this == o); }
  bool operator<(const String &o) const { return s_ < o.s_; }
  bool equals(const String &o) const { return s_ == o.s_; }
  bool equalsIgnoreCase(String o) const {
    String a(*this);
    a.toLowerCase(), o.toLowerCase();
    return a == o;
  }
  int compareTo(const String &o) const { return s_.compare(o.s_); }
  bool startsWith(const String &o, unsigned from = 0) const {
    return from <= s_.size() && !s_.compare(from, o.s_.size(), o.s_);
  }
  bool endsWith(const String &o) const { return length() >= o.length() && startsWith(o, length() - o.length()); }
  int indexOf(char c, unsigned from = 0) const { return place(s_.find(c, from)); }
  int indexOf(const String &o, unsigned from = 0) const { return place(s_.find(o.s_, from)); }
  int lastIndexOf(char c) const { return place(s_.rfind(c)); }
  int lastIndexOf(const String &o) const { return place(s_.rfind(o.s_)); }
  String substring(unsigned a) const { return a < s_.size() ? String(s_.substr(a)) : String(); }
  String substring(unsigned a, unsigned b) const {
    if (a > b) return substring(b, a);
    return a < s_.size() ? String(s_.substr(a, b - a)) : String();
  }
  void replace(const String &a, const String &b) {
    if (a.isEmpty()) return;
    for (size_t i = 0; (i = s_.find(a.s_, i)) != std::string::npos; i += b.s_.size()) s_.replace(i, a.s_.size(), b.s_);
  }
  void remove(unsigned i, unsigned n = ~0u) { if (i < s_.size()) s_.erase(i, n); }
  void toLowerCase() { for (char &c : s_) c = (char)tolower(c); }
  void toUpperCase() { for (char &c : s_) c = (char)toupper(c); }
  void trim() {
    size_t a = 0, b = s_.size();
    while (a < b && isspace((unsigned char)s_[a])) a++;
    while (b > a && isspace((unsigned char)s_[b - 1])) b--;
    s_ = s_.substr(a, b - a);
  }
  long toInt() const { return atol(c_str()); }
  float toFloat() const { return (float)atof(c_str()); }
  double toDouble() const { return atof(c_str()); }
  void toCharArray(char *b, unsigned n) const { snprintf(b, n, "%s", c_str()); }

 private:
  static int place(size_t i) { return i == std::string::npos ? -1 : (int)i; }
  void number(long long v, int base) {
    bool negative = v < 0 && base == 10;
    unsigned long long u = negative ? -v : base == 10 ? v : (uint32_t)v;
    do s_.insert(s_.begin(), "0123456789ABCDEF"[u % base]);
    while (u /= base);
    if (negative) s_.insert(s_.begin(), '-');
  }
  std::string s_;
};
inline String operator+(String a, const String &b) { return a += b; }
template <typename T> String operator+(String a, const T &b) { return a += b; }
inline String operator+(const char *a, const String &b) { return String(a) += b; }
