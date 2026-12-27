// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file storage/device_config.cpp
 * @brief Load/store for the append-only device-configuration record.
 *
 * The header comment of storage/device_config.hpp defines the record and the
 * rules for growing it; the static assertions below hold `DeviceConfig` to them.
 *
 * References:
 * - CRC-32 (IEEE 802.3), reflected, polynomial 0xEDB88320.
 */

#include "rosette/storage/device_config.hpp"

#include <stddef.h>
#include <string.h>

namespace rosette::storage {

namespace {

constexpr uint32_t kMagic = 0x52434647u;  // "RCFG"
constexpr uint16_t kVersion = 2u;

/// Version 1 is the same layout, ending before `ntp_server`.
constexpr uint16_t kVersionWithoutNtp = 1u;

static_assert(offsetof(DeviceConfig, ntp_server) == 122u
                  && offsetof(DeviceConfig, reserved) == 126u,
              "stored records fix the offset of every existing field");
static_assert(offsetof(DeviceConfig, reserved) + sizeof(DeviceConfig::reserved)
                  == sizeof(DeviceConfig),
              "name the last field here, and leave no padding after it");
static_assert(sizeof(DeviceConfig) <= kMaxDeviceConfigPayload,
              "firmware in the field refuses a longer record");

/**
 * @brief On-flash record header preceding the `DeviceConfig` payload.
 */
struct Header {
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t crc32;
};

/**
 * @brief Computes a reflected CRC-32 (IEEE 802.3) over @p data.
 *
 * A table-free bitwise implementation; the record is a few hundred bytes so the
 * per-byte loop cost is irrelevant and it keeps the footprint small.
 *
 * @param[in] data Input bytes.
 * @param[in] len Number of bytes.
 * @return The CRC-32 of the input.
 */
uint32_t crc32(const void* data, size_t len) noexcept
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

}  // namespace

bool load(Volume& volume, DeviceConfig& out, const char* path) noexcept {
    out = DeviceConfig{};

    uint8_t buffer[sizeof(Header) + kMaxDeviceConfigPayload];
    const size_t n = volume.read_file(path, buffer, sizeof(buffer));
    if (n < sizeof(Header)) {
        return false;
    }

    Header header;
    memcpy(&header, buffer, sizeof(header));
    const bool known_version = header.version == kVersion || header.version == kVersionWithoutNtp;
    if (header.magic != kMagic || !known_version || n != sizeof(Header) + header.payload_size) {
        return false;
    }

    const uint8_t* payload = buffer + sizeof(Header);
    if (crc32(payload, header.payload_size) != header.crc32) {
        return false;
    }

    // A version-1 payload ends in two padding bytes that lie where ntp_server starts.
    const size_t known_bytes = header.version == kVersionWithoutNtp
                                   ? offsetof(DeviceConfig, ntp_server)
                                   : sizeof(DeviceConfig);
    memcpy(&out, payload, header.payload_size < known_bytes ? header.payload_size : known_bytes);
    return true;
}

bool store(Volume& volume, const DeviceConfig& config, const char* path) noexcept {
    uint8_t buffer[sizeof(Header) + sizeof(DeviceConfig)];

    Header header;
    header.magic = kMagic;
    header.version = kVersion;
    header.payload_size = static_cast<uint16_t>(sizeof(DeviceConfig));
    header.crc32 = crc32(&config, sizeof(DeviceConfig));

    memcpy(buffer, &header, sizeof(header));
    memcpy(buffer + sizeof(Header), &config, sizeof(DeviceConfig));

    return volume.write_file(path, buffer, sizeof(buffer));
}

}  // namespace rosette::storage
