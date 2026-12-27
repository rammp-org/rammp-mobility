#include <array>

#include "check.hpp"
#include "rammp_math/fixed_vector.hpp"

using rammp::FixedVector;
using rammp::test::check;
using rammp::test::check_equal;

// Catches: a size or an order that is not std::vector's.
TEST_CASE("FixedVector.AsAVector") {
  FixedVector<int, 4> v{1, 2, 3};
  check_equal("size", v.size(), std::size_t(3));
  v.push_back(4);
  v.drop_front();
  check("the first gone, the others in order", v == FixedVector<int, 4>{2, 3, 4});
  v.emplace_back() = 7;
  check_equal("the new one", v.back(), 7);
  v.pop_back();
  v.resize(2);
  check("cut", v == FixedVector<int, 4>{2, 3});
  v.resize(3);
  check("grown by a zero, not by what was there", v == FixedVector<int, 4>{2, 3, 0});
  v.assign(2, 9);
  check("two nines", v == FixedVector<int, 4>{9, 9});
  const std::array<int, 3> other{5, 6, 7};
  v = other;
  check("taken from a span", v == FixedVector<int, 4>{5, 6, 7});
  v.clear();
  check("empty", v.empty() && v.begin() == v.end());
}

#ifdef NDEBUG
// Catches: a write past the end in a release build (a debug build stops at an assertion).
TEST_CASE("FixedVector.WhatDoesNotFitIsLeftOut") {
  FixedVector<int, 2> v{1, 2};
  v.push_back(3);
  check("still two", v == FixedVector<int, 2>{1, 2});
  v.resize(5);
  check_equal("no larger", v.size(), std::size_t(2));
}
#endif
