// Host stand-ins for the firmware's hardware: the parameter flash
// (configuration.h).
#pragma once

#include <cstddef>
#include <cstdint>

namespace vectorcontrol::test {

// The parameter storage, erased (all 0xFF) at start-up, and the writes made to
// it.
inline constexpr size_t kParamStorageSize = 512;
extern uint8_t param_storage[kParamStorageSize];
extern int param_storage_writes;

// Back to erased flash, no writes.
void erase_param_storage();

}  // namespace vectorcontrol::test
