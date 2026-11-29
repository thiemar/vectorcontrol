// Host stand-in for the firmware's parameter flash.
#include "host_support.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "configuration.h"

namespace vectorcontrol::test {

alignas(8) uint8_t param_storage[kParamStorageSize];
int param_storage_writes = 0;

void erase_param_storage() {
  std::memset(param_storage, 0xFF, sizeof(param_storage));
  param_storage_writes = 0;
}

namespace {
struct EraseAtStart {
  EraseAtStart() { erase_param_storage(); }
} erase_at_start;
}  // namespace

}  // namespace vectorcontrol::test

const void* configuration_storage(void) {
  return vectorcontrol::test::param_storage;
}

void configuration_storage_write(const void* data, size_t size) {
  using namespace vectorcontrol::test;
  if (size > sizeof(param_storage)) {
    std::fprintf(stderr,
                 "parameter block of %zu bytes does not fit the storage\n",
                 size);
    std::abort();
  }
  std::memset(param_storage, 0xFF, sizeof(param_storage));
  std::memcpy(param_storage, data, size);
  param_storage_writes++;
}
