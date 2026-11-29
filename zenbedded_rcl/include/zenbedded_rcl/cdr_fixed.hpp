// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ZENBEDDED_RCL__CDR_FIXED_HPP_
#define ZENBEDDED_RCL__CDR_FIXED_HPP_

// Statically sized, little-endian CDR writer/reader used by IDL-generated codecs.
//
// It deliberately mirrors the wire layout produced by
// zenbedded_transport/src/serialization.c so generated codecs are byte-compatible
// with the hand-written zcdr_* codecs and with ROS 2 (rmw/Fast-CDR):
//   - 4-byte encapsulation header {0x00, 0x01, 0x00, 0x00} (CDR_LE),
//   - alignment is computed relative to the start of the encapsulation
//     (i.e. relative to byte 4), exactly like the ALIGN_UP() macro there,
//   - no dynamic allocation, no exceptions, no standard containers.
//
// Generated codecs stream fields in wire order, so this helper never needs to
// compute a full offset table.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace zenbedded
{
namespace cdr
{

// Size of the CDR encapsulation header.
constexpr size_t kHeaderSize = 4;

constexpr size_t align_up(size_t value, size_t alignment)
{
  return alignment <= 1 ? value : (value + alignment - 1) & ~(alignment - 1);
}

// Align a cursor to `alignment`, measuring from the start of the encapsulation.
// The first payload byte (offset 4) is therefore always aligned.
constexpr size_t align_cursor(size_t cursor, size_t alignment)
{
  if (alignment <= 1)
  {
    return cursor;
  }
  if (cursor <= kHeaderSize)
  {
    return kHeaderSize;
  }
  return kHeaderSize + align_up(cursor - kHeaderSize, alignment);
}

// strnlen-compatible bounded length, tolerant of null.
inline size_t bounded_strlen(const char * s, size_t max_len)
{
  if (s == nullptr)
  {
    return 0;
  }
  size_t len = 0;
  while (len < max_len && s[len] != '\0')
  {
    ++len;
  }
  return len;
}

// True when `s` is longer than `max_len` (i.e. it would be truncated).
inline bool exceeds_max(const char * s, size_t max_len)
{
  return s != nullptr && bounded_strlen(s, max_len + 1) > max_len;
}

// Copy `src` into a fixed buffer, truncating to `dst_size - 1` and always
// null-terminating. Never allocates.
inline void copy_capped(char * dst, size_t dst_size, const char * src)
{
  if (dst_size == 0)
  {
    return;
  }
  if (src == nullptr)
  {
    dst[0] = '\0';
    return;
  }
  size_t i = 0;
  while ((i + 1) < dst_size && src[i] != '\0')
  {
    dst[i] = src[i];
    ++i;
  }
  dst[i] = '\0';
}

class Writer
{
public:
  Writer(uint8_t * buffer, size_t capacity) : buffer_(buffer), capacity_(capacity) {}

  void header()
  {
    const uint8_t encap[kHeaderSize] = {0x00, 0x01, 0x00, 0x00};
    put_raw(encap, kHeaderSize);
  }

  void align_to(size_t alignment) { cursor_ = align_cursor(cursor_, alignment); }

  void u8(uint8_t value) { put_primitive<uint8_t>(value); }
  void i8(int8_t value) { put_primitive<int8_t>(value); }
  void boolean(bool value) { put_primitive<uint8_t>(value ? 1u : 0u); }
  void u16(uint16_t value) { put_primitive<uint16_t>(value); }
  void i16(int16_t value) { put_primitive<int16_t>(value); }
  void u32(uint32_t value) { put_primitive<uint32_t>(value); }
  void i32(int32_t value) { put_primitive<int32_t>(value); }
  void u64(uint64_t value) { put_primitive<uint64_t>(value); }
  void i64(int64_t value) { put_primitive<int64_t>(value); }
  void f32(float value) { put_primitive<float>(value); }
  void f64(double value) { put_primitive<double>(value); }

  // CDR string: uint32 length (including the trailing NUL) followed by the bytes.
  void string(const char * value, size_t max_len)
  {
    const size_t len = bounded_strlen(value, max_len);
    align_to(4);
    put_primitive<uint32_t>(static_cast<uint32_t>(len + 1));
    if (len > 0)
    {
      put_raw(value, len);
    }
    const uint8_t terminator = 0;
    put_raw(&terminator, 1);
  }

  size_t cursor() const { return cursor_; }
  bool ok() const { return ok_; }

private:
  template <typename T>
  void put_primitive(T value)
  {
    align_to(sizeof(T));
    put_raw(&value, sizeof(T));
  }

  void put_raw(const void * src, size_t size)
  {
    if ((cursor_ + size) > capacity_)
    {
      ok_ = false;
      cursor_ += size;
      return;
    }
    if (buffer_ != nullptr)
    {
      memcpy(buffer_ + cursor_, src, size);
    }
    cursor_ += size;
  }

  uint8_t * buffer_;
  size_t capacity_;
  size_t cursor_ = 0;
  bool ok_ = true;
};

class Reader
{
public:
  Reader(const uint8_t * buffer, size_t size) : buffer_(buffer), size_(size) {}

  // Verifies the CDR_LE encapsulation header.
  bool header()
  {
    const uint8_t expected[kHeaderSize] = {0x00, 0x01, 0x00, 0x00};
    uint8_t actual[kHeaderSize] = {0, 0, 0, 0};
    if ((cursor_ + kHeaderSize) > size_)
    {
      ok_ = false;
      return false;
    }
    memcpy(actual, buffer_ + cursor_, kHeaderSize);
    cursor_ += kHeaderSize;
    return memcmp(actual, expected, kHeaderSize) == 0;
  }

  void align_to(size_t alignment) { cursor_ = align_cursor(cursor_, alignment); }

  uint8_t u8() { return get_primitive<uint8_t>(); }
  int8_t i8() { return get_primitive<int8_t>(); }
  bool boolean() { return get_primitive<uint8_t>() != 0; }
  uint16_t u16() { return get_primitive<uint16_t>(); }
  int16_t i16() { return get_primitive<int16_t>(); }
  uint32_t u32() { return get_primitive<uint32_t>(); }
  int32_t i32() { return get_primitive<int32_t>(); }
  uint64_t u64() { return get_primitive<uint64_t>(); }
  int64_t i64() { return get_primitive<int64_t>(); }
  float f32() { return get_primitive<float>(); }
  double f64() { return get_primitive<double>(); }

  // Reads a CDR string and returns a pointer into the input buffer (zero-copy).
  // The returned pointer is valid only while the input buffer is alive.
  const char * string()  // NOLINT(build/include_what_you_use): CDR field, not std::string
  {
    align_to(4);
    const uint32_t len = get_primitive<uint32_t>();
    if (!ok_ || len == 0)
    {
      return "";
    }
    if (cursor_ > size_)
    {
      ok_ = false;
      return "";
    }
    const char * start = reinterpret_cast<const char *>(buffer_ + cursor_);
    if (!skip(len))
    {
      return "";
    }
    return start;
  }

  // Returns a zero-copy view of `count` tightly packed elements of `alignment`.
  const uint8_t * data(size_t alignment, size_t count, size_t element_size)
  {
    align_to(alignment);
    if (cursor_ > size_)
    {
      ok_ = false;
      return nullptr;
    }
    const uint8_t * start = buffer_ + cursor_;
    if (!skip(count * element_size))
    {
      return nullptr;
    }
    return start;
  }

  size_t cursor() const { return cursor_; }
  bool ok() const { return ok_; }

private:
  template <typename T>
  T get_primitive()
  {
    align_to(sizeof(T));
    T value{};
    read_raw(&value, sizeof(T));
    return value;
  }

  void read_raw(void * dst, size_t size)
  {
    if ((cursor_ + size) > size_)
    {
      ok_ = false;
      cursor_ += size;
      return;
    }
    if (dst != nullptr)
    {
      memcpy(dst, buffer_ + cursor_, size);
    }
    cursor_ += size;
  }

  bool skip(size_t size)
  {
    if ((cursor_ + size) > size_)
    {
      ok_ = false;
      cursor_ += size;
      return false;
    }
    cursor_ += size;
    return true;
  }

  const uint8_t * buffer_;
  size_t size_;
  size_t cursor_ = 0;
  bool ok_ = true;
};

}  // namespace cdr
}  // namespace zenbedded

#endif  // ZENBEDDED_RCL__CDR_FIXED_HPP_
