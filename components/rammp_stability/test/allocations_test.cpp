// Every new of this program, counted. (In a file of its own, for the compiler not to look into them
// where they are used.)
#include <atomic>
#include <cstdlib>
#include <new>

namespace {
std::atomic<int> made = 0;
} // namespace

int allocations() { return made; }

void *operator new(std::size_t size) {
  ++made;
  if (void *memory = std::malloc(size > 0 ? size : 1)) {
    return memory;
  }
  throw std::bad_alloc();
}
void operator delete(void *memory) noexcept { std::free(memory); }
void operator delete(void *memory, std::size_t) noexcept { std::free(memory); }
