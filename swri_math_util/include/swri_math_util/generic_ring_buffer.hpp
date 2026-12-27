// *****************************************************************************
//
// Copyright (c) 2014-2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

#ifndef SWRI_MATH_UTIL__GENERIC_RING_BUFFER_HPP_
#define SWRI_MATH_UTIL__GENERIC_RING_BUFFER_HPP_

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace swri_math_util
{
/**
 * A buffer that holds a limited number of elements, and replaces the oldest one
 * when it is full.
 *
 * All of the elements are allocated when the buffer is created or resized, so
 * loading an element doesn't allocate any memory itself. T must have a default
 * constructor.
 *
 * The methods that return pointers return a null pointer if there is no such
 * element. The pointers are valid until the element is replaced, or the buffer
 * is resized, assigned to, or destroyed.
 */
template<class T>
class GenRingBuffer
{
public:
  static constexpr int kDefaultMaxSize = 16;

  GenRingBuffer()
  : GenRingBuffer(kDefaultMaxSize) {}

  /// Creates an empty buffer. It can't hold anything if the size isn't positive.
  explicit GenRingBuffer(int max_size)
  : slots_(SlotCount(max_size)) {}

  GenRingBuffer(const GenRingBuffer & other) = default;

  /// This leaves the other buffer empty, with a maximum size of 0.
  GenRingBuffer(GenRingBuffer && other) noexcept
  : slots_(std::move(other.slots_)),
    start_(std::exchange(other.start_, 0)),
    size_(std::exchange(other.size_, 0))
  {
    other.slots_.clear();
  }

  GenRingBuffer & operator=(const GenRingBuffer & other)
  {
    // If copying an element throws an exception, this doesn't change.
    GenRingBuffer copy(other);
    Swap(copy);
    return *this;
  }

  GenRingBuffer & operator=(GenRingBuffer && other) noexcept
  {
    GenRingBuffer moved(std::move(other));
    Swap(moved);
    return *this;
  }

  virtual ~GenRingBuffer() = default;

  /// Changes the maximum size. If the elements don't fit, this keeps the newest.
  void ResizeBuffer(int max_size)
  {
    std::vector<Slot> slots(SlotCount(max_size));
    const size_t size = std::min(size_, slots.size());
    const size_t first = start_ + size_ - size;
    for (size_t i = 0; i < size; ++i) {
      slots[i].value = std::move_if_noexcept(slots_[Wrap(first + i)].value);
    }
    slots_ = std::move(slots);
    start_ = 0;
    size_ = size;
  }

  int size() const
  {
    return static_cast<int>(size_);
  }

  int MaxSize() const
  {
    return static_cast<int>(slots_.size());
  }

  virtual T * operator[](int i)
  {
    return this->get(i);
  }

  /// Returns an element, counting from the oldest one.
  virtual T * get(int i = 0) const
  {
    return indexValid(i) ? Value(Wrap(start_ + i)) : nullptr;
  }

  /// Returns an element by its place in memory, even if nothing is loaded there.
  T * getRaw(int i) const
  {
    return i >= 0 && i < MaxSize() ? Value(i) : nullptr;
  }

  /// Returns the element that the next one to be loaded will replace.
  T * getLoad() const
  {
    return slots_.empty() ? nullptr : Value(Wrap(start_ + size_));
  }

  /// Returns an element, counting back from the newest one.
  T * getTail(int i = 0) const
  {
    return indexValid(i) ? Value(Wrap(start_ + size_ - 1 - i)) : nullptr;
  }

  void load(const T & element)
  {
    Push(element);
  }

  void load(T && element)
  {
    Push(std::move(element));
  }

  void load1(T element)
  {
    Push(std::move(element));
  }

  /// Removes the oldest element. The pointer is valid until it is replaced.
  T * pop()
  {
    if (size_ == 0) {
      return nullptr;
    }
    T * const oldest = Value(start_);
    start_ = Wrap(start_ + 1);
    --size_;
    return oldest;
  }

  bool indexValid(int i) const
  {
    return i >= 0 && i < size();
  }

  void clear()
  {
    if (size_ > 0) {
      start_ = Wrap(start_ + size_);
      size_ = 0;
    }
  }

private:
  /// This allows pointers to the elements of a vector of booleans.
  struct Slot
  {
    T value{};
  };

  static size_t SlotCount(int max_size)
  {
    return static_cast<size_t>(std::max(0, max_size));
  }

  /// Wraps an index that is less than twice the maximum size.
  size_t Wrap(size_t i) const
  {
    return i < slots_.size() ? i : i - slots_.size();
  }

  T * Value(size_t i) const
  {
    // Constant buffers have always allowed changes to their elements.
    return const_cast<T *>(&slots_[i].value);
  }

  template<class U>
  void Push(U && element)
  {
    if (slots_.empty()) {
      return;
    }
    slots_[Wrap(start_ + size_)].value = std::forward<U>(element);
    if (size_ < slots_.size()) {
      ++size_;
    } else {
      start_ = Wrap(start_ + 1);
    }
  }

  void Swap(GenRingBuffer & other) noexcept
  {
    std::swap(slots_, other.slots_);
    std::swap(start_, other.start_);
    std::swap(size_, other.size_);
  }

  std::vector<Slot> slots_;
  /// The index of the oldest element.
  size_t start_ = 0;
  size_t size_ = 0;
};
}  // namespace swri_math_util

#endif  // SWRI_MATH_UTIL__GENERIC_RING_BUFFER_HPP_
