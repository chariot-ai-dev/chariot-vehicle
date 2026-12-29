// check.hh: a minimal test harness (no dependency): TEST(name) { CHECK(...); } and a main().
#pragma once
#include <cstddef>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace check {
struct Case { const char* name; std::function<void()> fn; };
inline std::vector<Case>& cases() { static std::vector<Case> c; return c; }
inline int& failures() { static int f = 0; return f; }
struct Reg { Reg(const char* n, std::function<void()> f) { cases().push_back({n, std::move(f)}); } };
// An element that should be there. If it is not, that is a failure and not a crash which hides the other cases.
template <class V>
typename V::value_type nth(const V& v, size_t i) {
    if (i < v.size()) return v[i];
    ++failures(); std::printf("  FAIL element %zu of %zu\n", i, v.size());
    return typename V::value_type{};
}
template <class V>
typename V::value_type last(const V& v) { return nth(v, v.empty() ? 0 : v.size() - 1); }
}  // namespace check

#define TEST(name) static void test_##name(); static check::Reg reg_##name(#name, test_##name); \
    static void test_##name()
#define CHECK(cond) do { if (!(cond)) { ++check::failures(); \
    std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { auto va_ = (a); auto vb_ = (b); if (!(va_ == vb_)) { ++check::failures(); \
    std::printf("  FAIL %s:%d: %s == %s (%s vs %s)\n", __FILE__, __LINE__, #a, #b, \
    std::to_string(va_).c_str(), std::to_string(vb_).c_str()); } } while (0)
#define CHECK_NEAR(a, b, eps) do { double va_ = (a), vb_ = (b); if (!(va_ - vb_ < (eps) && vb_ - va_ < (eps))) { \
    ++check::failures(); std::printf("  FAIL %s:%d: %s ~ %s (%g vs %g)\n", __FILE__, __LINE__, #a, #b, va_, vb_); } } while (0)
#define CHECK_MAIN() int main() { std::setvbuf(stdout, nullptr, _IONBF, 0); for (auto& c : check::cases()) { int before = check::failures(); c.fn(); \
    std::printf("%s %s\n", check::failures() == before ? "ok  " : "FAIL", c.name); } \
    std::printf("%zu tests, %d failures\n", check::cases().size(), check::failures()); \
    return check::failures() ? 1 : 0; }
