#include "thor/edgestatus.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN 1
#endif
#ifndef NOMINMAX
#define NOMINMAX 1
#endif
#include <windows.h>
#else
#include <sys/mman.h>
#endif

#include <algorithm>
#include <new>

namespace valhalla {
namespace thor {

namespace {

size_t bytes_for(const uint32_t count) {
  return std::max<size_t>(count, 1) * sizeof(EdgeStatusInfo);
}

} // namespace

// Anonymous memory reads as zero, which is the unreached status, and the OS backs a page only when
// it is first written. new[] would construct, and so write, every status in the tile up front.
EdgeStatus::TileStatus EdgeStatus::Allocate(const uint32_t count) {
#ifdef _WIN32
  void* ptr = VirtualAlloc(nullptr, bytes_for(count), MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
#else
  void* ptr =
      mmap(nullptr, bytes_for(count), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  if (ptr == MAP_FAILED) {
    throw std::bad_alloc();
  }
#endif
  return {static_cast<EdgeStatusInfo*>(ptr), count};
}

void EdgeStatus::Release(const TileStatus& tile_status) {
#ifdef _WIN32
  VirtualFree(tile_status.statuses, 0, MEM_RELEASE);
#else
  munmap(tile_status.statuses, bytes_for(tile_status.count));
#endif
}

} // namespace thor
} // namespace valhalla
