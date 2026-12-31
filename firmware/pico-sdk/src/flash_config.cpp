#include "flash_config.hpp"

#include <cstring>
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico/multicore.h"

namespace spldsl::pico {

namespace {

constexpr size_t kConfigFlashBytes = 2 * FLASH_PAGE_SIZE;
static_assert(sizeof(PersistedConfig) <= kConfigFlashBytes, "PersistedConfig must fit in 2 flash pages (512B)");

// Reserve the final 4 KB flash sector (4 MB - 4 KB on RP2350).
constexpr uint32_t kConfigFlashOffset = PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE;

bool ops_load(PersistedConfig& out, void*) {
    return flash_config_load(out);
}

bool ops_save(const PersistedConfig& cfg, void*) {
    return flash_config_save(cfg);
}

bool ops_erase(void*) {
    return flash_config_erase();
}

} // namespace

bool flash_config_load(PersistedConfig& out) {
    const auto* flash_ptr = reinterpret_cast<const uint8_t*>(XIP_BASE + kConfigFlashOffset);
    std::memcpy(&out, flash_ptr, sizeof(PersistedConfig));
    return out.is_valid();
}

bool flash_config_save(const PersistedConfig& cfg) {
    PersistedConfig copy = cfg;
    copy.finalize_crc();

    uint8_t page[kConfigFlashBytes];
    std::memset(page, 0xFF, sizeof(page));
    std::memcpy(page, &copy, sizeof(PersistedConfig));

    multicore_lockout_start_blocking();
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(kConfigFlashOffset, FLASH_SECTOR_SIZE);
    flash_range_program(kConfigFlashOffset, page, sizeof(page));
    restore_interrupts(ints);
    multicore_lockout_end_blocking();

    PersistedConfig verify{};
    return flash_config_load(verify);
}

bool flash_config_erase() {
    multicore_lockout_start_blocking();
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(kConfigFlashOffset, FLASH_SECTOR_SIZE);
    restore_interrupts(ints);
    multicore_lockout_end_blocking();
    return true;
}

ConfigStoreOps make_flash_config_ops() {
    return ConfigStoreOps{ops_load, ops_save, ops_erase, nullptr};
}

} // namespace spldsl::pico
