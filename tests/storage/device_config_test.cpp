// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file tests/storage/device_config_test.cpp
 * @brief DeviceConfig records written by this, older, and newer firmware, and at other paths.
 *
 * Runs on the host volume (a backing file; `ROSETTE_STORAGE_FILE` picks it).
 *
 * - TC-STO-CFG-001: `store()` then `load()` returns every field, `ntp_server` included.
 * - TC-STO-CFG-002: a version-1 record (the layout before `ntp_server`)
 *   loads with its fields intact and `ntp_server` unset.
 * - TC-STO-CFG-003: a record with a bad CRC loads as defaults.
 * - TC-STO-CFG-004: a record longer than `DeviceConfig`, up to
 *   `kMaxDeviceConfigPayload`, loads the fields this build knows.
 * - TC-STO-CFG-005: a record shorter than `DeviceConfig` loads its fields and
 *   leaves the others at their defaults.
 * - TC-STO-CFG-006: damage past the known fields, an unknown version, and a
 *   length that disagrees with the file each load as defaults.
 * - TC-STO-CFG-007: records at different paths are independent, and a missing
 *   one loads as defaults.
 */

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "rosette/storage/device_config.hpp"
#include "rosette/storage/volume.hpp"

namespace {

namespace sto = rosette::storage;

int g_failures = 0;

void check(bool ok, const char* what) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) {
        ++g_failures;
    }
}

/// The version-1 payload layout, as firmware before `ntp_server` wrote it.
struct V1 {
    sto::NetMode net_mode;
    uint8_t static_ip[4];
    uint8_t static_mask[4];
    uint8_t static_gw[4];
    uint8_t static_dns[4];
    char agent_host[64];
    uint16_t agent_port;
    uint32_t client_key;
    uint16_t domain_id;
    char node_namespace[32];
};

struct Header {
    uint32_t magic;
    uint16_t version;
    uint16_t payload_size;
    uint32_t crc32;
};

uint32_t crc32(const void* data, std::size_t len) {
    const auto* p = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
        }
    }

    return ~crc;
}

/// @brief Writes a version-1 record naming an agent, with its tail padding set to 0xFF.
bool write_v1(sto::Volume& volume, bool corrupt_crc) {
    uint8_t buffer[sizeof(Header) + sizeof(V1)];
    std::memset(buffer, 0xFF, sizeof(buffer));
    V1 v1{};
    std::memset(&v1, 0xFF, sizeof(v1));
    v1.net_mode = sto::NetMode::dhcp;
    std::snprintf(v1.agent_host, sizeof(v1.agent_host), "%s", "10.1.2.3");
    v1.agent_port = 9999u;
    v1.client_key = 0xCAFEF00Du;
    v1.domain_id = 7u;
    std::snprintf(v1.node_namespace, sizeof(v1.node_namespace), "%s", "unit7");

    const Header header{0x52434647u, 1u, static_cast<uint16_t>(sizeof(V1)),
                        crc32(&v1, sizeof(V1)) ^ (corrupt_crc ? 1u : 0u)};
    std::memcpy(buffer, &header, sizeof(header));
    std::memcpy(buffer + sizeof(header), &v1, sizeof(v1));
    return volume.write_file(sto::kDeviceConfigPath, buffer, sizeof(buffer));
}

/// @brief A config whose tested fields all differ from their defaults.
sto::DeviceConfig static_ip_config() {
    sto::DeviceConfig config{};
    config.net_mode = sto::NetMode::static_ip;
    config.static_ip[0] = 10u;
    config.static_ip[3] = 50u;
    config.agent_port = 9999u;
    config.domain_id = 7u;
    config.ntp_server[0] = 192u;
    config.ntp_server[3] = 2u;
    return config;
}

/// @brief Writes static_ip_config() cut or extended (with 0xA5) to @p payload_size bytes.
bool write_sized(sto::Volume& volume, uint16_t version, std::size_t payload_size) {
    const sto::DeviceConfig config = static_ip_config();
    uint8_t payload[sto::kMaxDeviceConfigPayload];
    std::memset(payload, 0xA5, sizeof(payload));
    std::memcpy(payload, &config, sizeof(config));

    const Header header{0x52434647u, version, static_cast<uint16_t>(payload_size),
                        crc32(payload, payload_size)};
    uint8_t file[sizeof(Header) + sizeof(payload)];
    std::memcpy(file, &header, sizeof(header));
    std::memcpy(file + sizeof(header), payload, payload_size);
    return volume.write_file(sto::kDeviceConfigPath, file, sizeof(header) + payload_size);
}

/// @brief Rewrites the stored record with its last byte inverted, or removed when @p truncate.
bool damage_last_byte(sto::Volume& volume, bool truncate) {
    uint8_t file[sizeof(Header) + sto::kMaxDeviceConfigPayload];
    const std::size_t size = volume.read_file(sto::kDeviceConfigPath, file, sizeof(file));
    if (size == 0u) {
        return false;
    }

    file[size - 1u] ^= 0xFFu;
    return volume.write_file(sto::kDeviceConfigPath, file, truncate ? size - 1u : size);
}

/// @brief True when the fields static_ip_config() sets hold those values.
bool holds_static_ip_config(const sto::DeviceConfig& config) {
    return config.net_mode == sto::NetMode::static_ip && config.static_ip[0] == 10u
           && config.static_ip[3] == 50u && config.agent_port == 9999u && config.domain_id == 7u
           && config.ntp_server[0] == 192u && config.ntp_server[3] == 2u;
}

/// @brief True when the fields static_ip_config() sets are all at their defaults.
bool holds_defaults(const sto::DeviceConfig& config) {
    return config.net_mode == sto::NetMode::dhcp && config.static_ip[0] == 0u
           && config.static_ip[3] == 0u && config.agent_port == 8888u && config.domain_id == 0u
           && config.ntp_server[0] == 0u && config.ntp_server[3] == 0u;
}

/// @brief TC-STO-CFG-004 and 005: records from newer and older firmware.
void check_other_lengths(sto::Volume& volume) {
    for (const std::size_t size : {sizeof(sto::DeviceConfig) + 1u, sizeof(sto::DeviceConfig) + 96u,
                                   sto::kMaxDeviceConfigPayload}) {
        sto::DeviceConfig longer{};
        const bool loaded = write_sized(volume, 2u, size) && sto::load(volume, longer);
        check(loaded && holds_static_ip_config(longer),
              "TC-STO-CFG-004 a longer record loads the fields this build knows");
    }

    sto::DeviceConfig shorter{};
    const bool loaded = write_sized(volume, 2u, offsetof(sto::DeviceConfig, agent_port))
                        && sto::load(volume, shorter);
    check(loaded && shorter.net_mode == sto::NetMode::static_ip && shorter.static_ip[3] == 50u,
          "TC-STO-CFG-005 a shorter record keeps the fields it holds");
    check(shorter.agent_port == 8888u && shorter.client_key == sto::DeviceConfig{}.client_key
              && shorter.domain_id == 0u && shorter.ntp_server[0] == 0u,
          "TC-STO-CFG-005 a shorter record leaves the other fields at their defaults");
}

/// @brief TC-STO-CFG-006: files that are not a valid record this build can read.
void check_refused(sto::Volume& volume) {
    const std::size_t newer = sizeof(sto::DeviceConfig) + 32u;

    sto::DeviceConfig config = static_ip_config();
    bool written = write_sized(volume, 2u, newer) && damage_last_byte(volume, false);
    check(written && !sto::load(volume, config) && holds_defaults(config),
          "TC-STO-CFG-006 damage past the known fields loads as defaults");

    config = static_ip_config();
    written = write_sized(volume, 3u, sizeof(sto::DeviceConfig));
    check(written && !sto::load(volume, config) && holds_defaults(config),
          "TC-STO-CFG-006 an unknown version loads as defaults");

    config = static_ip_config();
    written = write_sized(volume, 2u, newer) && damage_last_byte(volume, true);
    check(written && !sto::load(volume, config) && holds_defaults(config),
          "TC-STO-CFG-006 a file shorter than its payload_size loads as defaults");
}

/// @brief TC-STO-CFG-007: the path argument of load() and store().
void check_paths(sto::Volume& volume) {
    constexpr char kFactoryPath[] = "/factory.cfg";
    sto::DeviceConfig config = static_ip_config();
    const bool absent =
        volume.remove_file(kFactoryPath) && !sto::load(volume, config, kFactoryPath);
    check(absent && holds_defaults(config), "TC-STO-CFG-007 a missing record loads as defaults");

    const bool written = sto::store(volume, sto::DeviceConfig{})
                         && sto::store(volume, static_ip_config(), kFactoryPath);
    sto::DeviceConfig board = static_ip_config();
    sto::DeviceConfig factory{};
    const bool loaded = sto::load(volume, board) && sto::load(volume, factory, kFactoryPath);
    check(written && loaded && holds_defaults(board) && holds_static_ip_config(factory),
          "TC-STO-CFG-007 records at two paths are independent");
}

}  // namespace

int main() {
    sto::Volume volume;
    if (!volume.ok()) {
        std::printf("could not mount the storage volume\n");
        return 1;
    }

    sto::DeviceConfig stored{};
    stored.client_key = 0x11223344u;
    stored.ntp_server[0] = 192u;
    stored.ntp_server[1] = 168u;
    stored.ntp_server[2] = 1u;
    stored.ntp_server[3] = 2u;
    sto::DeviceConfig loaded{};
    const bool round_trip = sto::store(volume, stored) && sto::load(volume, loaded);
    check(round_trip && loaded.client_key == 0x11223344u && loaded.ntp_server[0] == 192u
              && loaded.ntp_server[3] == 2u,
          "TC-STO-CFG-001 a version-2 record round-trips, ntp_server included");

    sto::DeviceConfig from_v1{};
    const bool v1_loaded = write_v1(volume, false) && sto::load(volume, from_v1);
    const bool no_ntp = from_v1.ntp_server[0] == 0u && from_v1.ntp_server[1] == 0u
                        && from_v1.ntp_server[2] == 0u && from_v1.ntp_server[3] == 0u;
    check(v1_loaded && std::strcmp(from_v1.agent_host, "10.1.2.3") == 0
              && from_v1.agent_port == 9999u && from_v1.client_key == 0xCAFEF00Du
              && from_v1.domain_id == 7u && std::strcmp(from_v1.node_namespace, "unit7") == 0,
          "TC-STO-CFG-002 a version-1 record keeps its fields");
    check(no_ntp, "TC-STO-CFG-002 a version-1 record names no NTP server");

    sto::DeviceConfig corrupt{};
    const bool corrupt_loaded = write_v1(volume, true) && sto::load(volume, corrupt);
    check(!corrupt_loaded && corrupt.agent_port == sto::DeviceConfig{}.agent_port,
          "TC-STO-CFG-003 a record with a bad CRC loads as defaults");

    check_other_lengths(volume);
    check_refused(volume);
    check_paths(volume);

    std::printf(g_failures == 0 ? "ALL PASS\n" : "%d FAILURE(S)\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
