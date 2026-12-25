#pragma once

#include "config_store.hpp"

namespace spldsl::pico {

// Read startup-config from the last 4 KB flash sector. Returns true if valid.
bool flash_config_load(PersistedConfig& out);

// Save running-config to the last 4 KB flash sector (multicore-safe via lockout).
bool flash_config_save(const PersistedConfig& cfg);

// Erase startup-config sector in flash (multicore-safe via lockout).
bool flash_config_erase();

// ConfigStoreOps adapter for SerialConsole.
ConfigStoreOps make_flash_config_ops();

} // namespace spldsl::pico
