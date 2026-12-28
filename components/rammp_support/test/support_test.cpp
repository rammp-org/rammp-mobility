// Tests for what the planner leans on: settings by name, work done side by side, lists that stay in
// place until they are long.

#include <algorithm>
#include <atomic>
#include <limits>
#include <memory>
#include <numeric>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "check.hpp"

#include "rammp_support/hash.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/scope.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/small_vector.hpp"
#include "rammp_support/threads.hpp"
#include "rammp_support/workers.hpp"

using namespace rammp;
using namespace rammp::test;

namespace {
Setting<int> setting_count("Test.Count", 3, "How many.");
Setting<float> setting_share("Test.Share", 0.25f, "How much.");
} // namespace

TEST_CASE("Support.Setting.ReadAndSet") {
  check_equal("an int as it was made", setting_count.get(), 3);
  check_equal("a float as it was made", setting_share.get(), 0.25f, 0.0);
  AnySetting *count = AnySetting::find("test.count");
  if (!check_there("found, whatever its letters' case", count)) {
    return;
  }
  check("the same one", count == &setting_count);
  check("a whole one", count->is_whole());
  count->set_number(7.9);
  check_equal("without its fraction", setting_count.get(), 7);
  count->reset();
  check_equal("back to what it was made with", setting_count.get(), 3);
  for (const int large : {20000001, 2147483647, -2147483647 - 1}) {
    count->set_number(large);
    check("a large one as it is", setting_count.get() == large && count->number() == large);
  }
  count->set_number(1e300);
  check_equal("the most there is", setting_count.get(), 2147483647);
  count->set_number(-1e300);
  check_equal("and the least", setting_count.get(), -2147483647 - 1);
  count->reset();
  count->set_number(nan_reading<double>());
  setting_share.set(nan_reading<float>());
  check("what is no number changes nothing",
        setting_count.get() == 3 && setting_share.get() == 0.25f);
  count->reset();
  check("none of another name", AnySetting::find("Test.Counts") == nullptr);
  check("nor of a part of one", AnySetting::find("Test.Coun") == nullptr);
  int found = 0;
  for (const AnySetting *at = AnySetting::first(); at; at = at->next()) {
    found += at == &setting_count || at == &setting_share ? 1 : 0;
  }
  check_equal("both on the list, once", found, 2);
}

TEST_CASE("Support.Setting.ForAScope") {
  {
    const SettingFor share("Test.Share", 0.5);
    check("there is one", share.found());
    check_equal("set for the scope", setting_share.get(), 0.5f, 0.0);
    const SettingFor none("Test.None", 1.0);
    check_not("there is none", none.found());
  }
  check_equal("and as it was after it", setting_share.get(), 0.25f, 0.0);
  {
    Setting<int> passing("Test.Passing", 1, "Here for a while.");
    check("on the list while it lives", AnySetting::find("Test.Passing") == &passing);
  }
  check("and off it after", AnySetting::find("Test.Passing") == nullptr);
  check("the others still on it", AnySetting::find("Test.Share") == &setting_share);
}

namespace {
/// What any workers have to do.
void check_workers(const std::string &who) {
  for (const int count : {0, 1, 2, 3, 100}) {
    std::vector<std::atomic<int>> calls(static_cast<std::size_t>(count));
    parallel_for(count, [&](int index) { calls[static_cast<std::size_t>(index)] += 1; });
    check(text("%s: each of %d once", who, count),
          std::all_of(calls.begin(), calls.end(), [](const auto &n) { return n == 1; }));
  }
  Task<std::string> none;
  check_not(who + ": no work, no task", none.is_valid());
  const Task<std::string> made = Task<std::string>::done("done");
  check(who + ": one made done", made.is_valid() && made.is_done() && made.result() == "done");
  std::vector<Task<int>> tasks;
  for (int index = 0; index < 20; ++index) {
    // Work that has work done side by side in it.
    tasks.push_back(Task<int>::start([index] {
      std::vector<int> part(8);
      parallel_for(8, [&](int i) { part[static_cast<std::size_t>(i)] = index * i; });
      return std::accumulate(part.begin(), part.end(), 0);
    }));
  }
  bool right = true;
  for (int index = 0; index < 20; ++index) {
    right &= tasks[static_cast<std::size_t>(index)].result() == 28 * index;
  }
  check(who + ": what each made", right);
}
} // namespace

TEST_CASE("Support.Workers.InTurn") {
  check_workers("in turn");
  int ran = 0;
  {
    const Task<int> task = Task<int>::start([&] { return ++ran; });
    check_equal("not begun until it is asked for", ran, 0);
    task.wait();
    task.wait();
    check_equal("then once", ran, 1);
    const Task<int> dropped = Task<int>::start([&] { return ++ran; });
  }
  check_equal("and not at all when it never is", ran, 1);
  const Task<int> unwanted = Task<int>::start([&] { return ++ran; });
  unwanted.drop();
  unwanted.drop();
  check("nor when it is not wanted", ran == 1 && unwanted.is_done());
}

TEST_CASE("Support.Workers.ThreadsDrop") {
  // One thread, held up: what is behind it is dropped without being begun; what has been begun is
  // waited for.
  Threads threads(1);
  Workers::use(&threads);
  const OnExit back([] { Workers::use(nullptr); });
  std::atomic<bool> begun{false}, go{false}, ended{false};
  std::atomic<int> ran{0};
  const Task<int> first = Task<int>::start([&] {
    begun = true;
    while (!go) {
      std::this_thread::yield();
    }
    ended = true;
    return ++ran;
  });
  while (!begun) {
    std::this_thread::yield();
  }
  const Task<int> second = Task<int>::start([&] { return ++ran; });
  second.drop();
  check("not begun", ran == 0 && second.is_done());
  go = true;
  first.drop();
  check("begun: waited for", ended && ran == 1);
}

TEST_CASE("Support.Workers.Threads") {
  for (const int count : {1, 4}) {
    Threads threads(count);
    Workers::use(&threads);
    const OnExit back([] { Workers::use(nullptr); });
    for (int again = 0; again < 20; ++again) {
      check_workers(text("%d threads", count));
    }
  }
}

TEST_CASE("Support.SmallVector.AsAVector") {
  // The same calls on both, in place and beyond it, with values that own something.
  SmallVector<std::string, 4> small;
  std::vector<std::string> plain;
  const auto same = [&](const std::string &what) {
    check(what,
          small.size() == plain.size() && std::equal(small.begin(), small.end(), plain.begin()));
  };
  for (int index = 0; index < 11; ++index) {
    const std::string value(static_cast<std::size_t>(3 * index), static_cast<char>('a' + index));
    small.push_back(value);
    plain.push_back(value);
    same(text("%d pushed", index + 1));
    // One of its own, which moves as it grows.
    small.push_back(small.front());
    plain.push_back(std::string(plain.front()));
    same(text("%d pushed, and its first again", index + 1));
  }
  small.erase(2);
  plain.erase(plain.begin() + 2);
  same("one out of the middle");
  small.pop_back();
  plain.pop_back();
  same("the last off");
  SmallVector<std::string, 4> copy = small;
  check("a copy", std::equal(copy.begin(), copy.end(), plain.begin(), plain.end()));
  const SmallVector<std::string, 4> moved = std::move(copy);
  check("moved on", std::equal(moved.begin(), moved.end(), plain.begin(), plain.end()));
  small.resize(3);
  plain.resize(3);
  same("cut");
  small.resize(6);
  plain.resize(6);
  same("longer again, with empty ones");
  small.assign(2, "x");
  plain.assign(2, "x");
  same("assigned");
  copy = small;
  small = std::move(copy);
  same("there and back");
  small.clear();
  check("empty", small.empty());
  SmallVector<std::unique_ptr<int>, 2> own;
  for (int index = 0; index < 5; ++index) {
    own.push_back(std::make_unique<int>(index));
  }
  check_equal("what cannot be copied", *own[4], 4);
}

TEST_CASE("Support.Lists") {
  // Of equals, which goes where is settled: the first of the greatest is put last.
  struct Item {
    int key;
    char name;
  };
  std::vector<Item> few = {{2, 'a'}, {1, 'b'}, {2, 'c'}, {1, 'd'}};
  sort(few, [](const Item &a, const Item &b) { return a.key < b.key; });
  std::string order;
  for (const Item &item : few) {
    order += item.name;
  }
  check_equal("a few in order", order, std::string("bdca"));
  std::vector<int> many = {5, 3, 9, 1, 7, 2, 8, 6, 4, 0};
  sort(many);
  check("more than a few", std::is_sorted(many.begin(), many.end()));
  add_unique(many, 3);
  add_unique(many, 11);
  check_equal("only what is new", count(many), 11);
  check_equal("where the first is", index_of(many, [](int value) { return value > 4; }), 5);
  check_equal("nowhere", index_of(many, [](int value) { return value > 40; }), kNone);
  check("words in a text", mentions("a wheel up", "wheel") && !mentions("a wheel up", "heels"));
  check("whatever their case",
        mentions("over AttitudeFaultDeg", "fault") && mentions("A Hold", "HOLD"));
  const std::vector<std::string> words = {"a", "", "a"};
  check_equal("in one", join(words, "; "), std::string("a; ; a"));
  const double bytes[2] = {1.0, 2.0};
  check("a hash tells the order",
        hash64(bytes, 16) != hash64(bytes + 1, 8) && hash64(bytes, 8) != hash64(bytes, 8, 1));
  check("one of nothing", hash64(nullptr, 0) == hash64(bytes, 0));
  std::vector<std::unique_ptr<int>> own, more;
  more.push_back(std::make_unique<int>(4));
  append(own, std::move(more));
  check("what cannot be copied goes after the others", count(own) == 1 && *own[0] == 4);
}
