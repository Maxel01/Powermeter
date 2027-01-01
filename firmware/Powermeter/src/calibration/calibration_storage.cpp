#include "calibration_storage.h"
#include "../hal/board_config.h"
#include "../debug/debug_serial.h"

#include <FlashIAP.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

constexpr uint32_t CAL_FLASH_MAGIC   = 0x504D4346UL; // "PMCF"
constexpr uint32_t CAL_FLASH_VERSION = 1UL;
constexpr uint32_t XIAO_BOOTLOADER_START = 0x000F4000UL;
constexpr uint32_t MAX_WRITE_BUF_SIZE = 256UL;

struct alignas(4) FlashCalibrationRecord {
    uint32_t magic;
    uint32_t version;
    uint8_t  validMask;
    uint8_t  reserved[3];
    float    scaleLeft;
    float    scaleRight;
    float    crankLengthMm;
    uint32_t crc32;
};

static_assert(sizeof(FlashCalibrationRecord) % 4 == 0,
              "FlashCalibrationRecord must be 4-byte aligned in size");

CalibrationConfig s_config = {0, 0.0f, 0.0f, 0.0f};
bool s_flashDirty = false;

uint32_t computeCrc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (crc & 1UL) {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

uint32_t computeRecordCrc(const FlashCalibrationRecord& rec) {
    return computeCrc32(reinterpret_cast<const uint8_t*>(&rec),
                        offsetof(FlashCalibrationRecord, crc32));
}

bool isAddressSafe(mbed::FlashIAP& flash, uint32_t addr, uint32_t& sectorSizeOut) {
    const uint32_t flashStart = flash.get_flash_start();
    const uint32_t flashEnd   = flashStart + flash.get_flash_size();

    if (addr < flashStart || addr >= flashEnd) {
        DEBUG_PRINTLN("[CalFlash] Error: address outside flash bounds.");
        return false;
    }

    const uint32_t sectorSize = flash.get_sector_size(addr);
    if (sectorSize == 0 || (addr % sectorSize) != 0) {
        DEBUG_PRINTLN("[CalFlash] Error: address not sector-aligned.");
        return false;
    }

    if (addr > flashEnd - sectorSize) {
        DEBUG_PRINTLN("[CalFlash] Error: sector extends past end of flash.");
        return false;
    }

#if defined(BOARD_XIAO_BLE_SENSE)
    if (addr + sectorSize > XIAO_BOOTLOADER_START) {
        DEBUG_PRINTLN("[CalFlash] Error: address overlaps XIAO UF2 bootloader region.");
        return false;
    }
#endif

    sectorSizeOut = sectorSize;
    return true;
}

bool isRecordValid(const FlashCalibrationRecord& rec) {
    if (rec.magic != CAL_FLASH_MAGIC || rec.version != CAL_FLASH_VERSION) {
        return false;
    }
    if (rec.crc32 != computeRecordCrc(rec)) {
        return false;
    }
    if ((rec.validMask & ~CalValidMask::All) != 0) {
        return false;
    }
    if ((rec.validMask & CalValidMask::ScaleLeft) && !isValidScale(rec.scaleLeft)) {
        return false;
    }
    if ((rec.validMask & CalValidMask::ScaleRight) && !isValidScale(rec.scaleRight)) {
        return false;
    }
    if ((rec.validMask & CalValidMask::CrankLength) && !isValidCrankLengthMm(rec.crankLengthMm)) {
        return false;
    }
    return true;
}

void buildRecord(const CalibrationConfig& cfg, FlashCalibrationRecord& rec) {
    memset(&rec, 0, sizeof(rec));
    rec.magic         = CAL_FLASH_MAGIC;
    rec.version       = CAL_FLASH_VERSION;
    rec.validMask     = cfg.validMask & CalValidMask::All;
    rec.scaleLeft     = (rec.validMask & CalValidMask::ScaleLeft)   ? cfg.scaleLeft     : 0.0f;
    rec.scaleRight    = (rec.validMask & CalValidMask::ScaleRight)  ? cfg.scaleRight    : 0.0f;
    rec.crankLengthMm = (rec.validMask & CalValidMask::CrankLength) ? cfg.crankLengthMm : 0.0f;
    rec.crc32         = computeRecordCrc(rec);
}

} // namespace

bool isValidScale(float scale) {
    return isfinite(scale) && scale != 0.0f && fabsf(scale) < 10.0f;
}

bool isValidCrankLengthMm(float crankLengthMm) {
    return isfinite(crankLengthMm) && crankLengthMm >= 100.0f && crankLengthMm <= 250.0f;
}

void initCalibrationStorage() {
    s_config = {0, 0.0f, 0.0f, 0.0f};
    s_flashDirty = false;

    mbed::FlashIAP flash;
    if (flash.init() != 0) {
        DEBUG_PRINTLN("[CalFlash] FlashIAP init failed.");
        return;
    }

    uint32_t sectorSize = 0;
    if (isAddressSafe(flash, BOARD_CAL_FLASH_ADDR, sectorSize)) {
        FlashCalibrationRecord rec;
        if (flash.read(&rec, BOARD_CAL_FLASH_ADDR, sizeof(rec)) == 0 && isRecordValid(rec)) {
            s_config.validMask     = rec.validMask;
            s_config.scaleLeft     = (rec.validMask & CalValidMask::ScaleLeft)   ? rec.scaleLeft     : 0.0f;
            s_config.scaleRight    = (rec.validMask & CalValidMask::ScaleRight)  ? rec.scaleRight    : 0.0f;
            s_config.crankLengthMm = (rec.validMask & CalValidMask::CrankLength) ? rec.crankLengthMm : 0.0f;
            DEBUG_PRINT("[CalFlash] Loaded valid config | mask=0x");
            DEBUG_PRINTLN(s_config.validMask, HEX);
        } else {
            DEBUG_PRINTLN("[CalFlash] No valid calibration config in flash.");
        }
    }

    flash.deinit();
}

const CalibrationConfig& getCalibrationConfig() {
    return s_config;
}

bool stageCalibrationConfig(const CalibrationConfig& patch, uint8_t clearMask, bool& changedOut) {
    changedOut = false;
    const uint8_t updateMask = patch.validMask & CalValidMask::All;
    const uint8_t wipeMask   = clearMask & CalValidMask::All;

    if ((updateMask & CalValidMask::ScaleLeft) && !isValidScale(patch.scaleLeft)) {
        DEBUG_PRINTLN("[CalFlash] Rejected invalid scaleLeft.");
        return false;
    }
    if ((updateMask & CalValidMask::ScaleRight) && !isValidScale(patch.scaleRight)) {
        DEBUG_PRINTLN("[CalFlash] Rejected invalid scaleRight.");
        return false;
    }
    if ((updateMask & CalValidMask::CrankLength) && !isValidCrankLengthMm(patch.crankLengthMm)) {
        DEBUG_PRINTLN("[CalFlash] Rejected invalid crankLengthMm.");
        return false;
    }

    // Merge patch onto existing config so untouched fields are preserved
    CalibrationConfig merged = s_config;

    if (wipeMask & CalValidMask::ScaleLeft) {
        merged.validMask &= ~CalValidMask::ScaleLeft;
        merged.scaleLeft = 0.0f;
    }
    if (wipeMask & CalValidMask::ScaleRight) {
        merged.validMask &= ~CalValidMask::ScaleRight;
        merged.scaleRight = 0.0f;
    }
    if (wipeMask & CalValidMask::CrankLength) {
        merged.validMask &= ~CalValidMask::CrankLength;
        merged.crankLengthMm = 0.0f;
    }

    if (updateMask & CalValidMask::ScaleLeft) {
        merged.validMask |= CalValidMask::ScaleLeft;
        merged.scaleLeft = patch.scaleLeft;
    }
    if (updateMask & CalValidMask::ScaleRight) {
        merged.validMask |= CalValidMask::ScaleRight;
        merged.scaleRight = patch.scaleRight;
    }
    if (updateMask & CalValidMask::CrankLength) {
        merged.validMask |= CalValidMask::CrankLength;
        merged.crankLengthMm = patch.crankLengthMm;
    }

    FlashCalibrationRecord curRec;
    FlashCalibrationRecord newRec;
    buildRecord(s_config, curRec);
    buildRecord(merged, newRec);

    if (memcmp(&curRec, &newRec, sizeof(FlashCalibrationRecord)) == 0 && !s_flashDirty) {
        DEBUG_PRINTLN("[CalFlash] Config unchanged, skipped flash write.");
        return true;
    }

    s_config = merged;
    s_flashDirty = true;
    changedOut = true;
    return true;
}

bool hasPendingCalibrationSave() {
    return s_flashDirty;
}

bool commitCalibrationConfigToFlash() {
    if (!s_flashDirty) {
        return true;
    }
    // Clear dirty flag up front so a flash failure cannot trigger an infinite disconnect loop
    s_flashDirty = false;

    FlashCalibrationRecord newRec;
    buildRecord(s_config, newRec);

    mbed::FlashIAP flash;
    if (flash.init() != 0) {
        DEBUG_PRINTLN("[CalFlash] FlashIAP init failed on save.");
        return false;
    }

    uint32_t sectorSize = 0;
    if (!isAddressSafe(flash, BOARD_CAL_FLASH_ADDR, sectorSize)) {
        flash.deinit();
        return false;
    }

    // Skip erase/program if flash already contains the exact same record
    FlashCalibrationRecord existingRec;
    if (flash.read(&existingRec, BOARD_CAL_FLASH_ADDR, sizeof(existingRec)) == 0 &&
        memcmp(&existingRec, &newRec, sizeof(FlashCalibrationRecord)) == 0) {
        flash.deinit();
        DEBUG_PRINTLN("[CalFlash] Config unchanged, skipped flash write.");
        return true;
    }

    const uint32_t pageSize = flash.get_page_size();
    if (pageSize == 0) {
        flash.deinit();
        return false;
    }

    const uint32_t writeSize = ((sizeof(FlashCalibrationRecord) + pageSize - 1UL) / pageSize) * pageSize;
    if (writeSize > MAX_WRITE_BUF_SIZE || writeSize > sectorSize) {
        DEBUG_PRINTLN("[CalFlash] Write size exceeds buffer or sector size.");
        flash.deinit();
        return false;
    }

    alignas(4) uint8_t writeBuf[MAX_WRITE_BUF_SIZE];
    memset(writeBuf, 0xFF, writeSize);
    memcpy(writeBuf, &newRec, sizeof(FlashCalibrationRecord));

    bool ok = false;
    if (flash.erase(BOARD_CAL_FLASH_ADDR, sectorSize) == 0 &&
        flash.program(writeBuf, BOARD_CAL_FLASH_ADDR, writeSize) == 0) {
        FlashCalibrationRecord verifyRec;
        if (flash.read(&verifyRec, BOARD_CAL_FLASH_ADDR, sizeof(verifyRec)) == 0 &&
            memcmp(&verifyRec, &newRec, sizeof(FlashCalibrationRecord)) == 0) {
            ok = true;
            DEBUG_PRINT("[CalFlash] Saved config | mask=0x");
            DEBUG_PRINTLN(s_config.validMask, HEX);
        } else {
            DEBUG_PRINTLN("[CalFlash] Verification readback mismatch.");
        }
    } else {
        DEBUG_PRINTLN("[CalFlash] Flash erase/program failed.");
    }

    flash.deinit();
    return ok;
}
