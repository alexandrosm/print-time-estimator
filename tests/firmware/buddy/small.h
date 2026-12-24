#pragma once
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#define debug_assert(x) ((void)0)
#define bsod(...) (fprintf(stderr, __VA_ARGS__), abort())
#define fatal_error(...) abort()
#define LOG_COMPONENT_DEF(...)
#define log_warning(...)
namespace buddy {
struct InterruptDisabler { InterruptDisabler() {} ~InterruptDisabler() {} };
}
template <class K, class V, auto N> struct EnumArray {
  struct Pair { K key; V value; };
  constexpr EnumArray(std::initializer_list<Pair>) {}
  constexpr V get_or(K, V other) const { return other; }
};
