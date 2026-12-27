// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file storage/device_config.hpp
 * @brief Persistent device configuration the firmware reads at boot.
 *
 * A single fixed-layout record stored at `/device.cfg` on the board storage
 * volume. It holds the values the micro-ROS client needs before it can reach
 * the Agent, so a deployed board can be re-addressed (new Agent endpoint,
 * static IP, namespace, client key) without recompiling or reflashing the
 * application image.
 *
 * The file is a 12-byte header followed by a byte-for-byte copy of `DeviceConfig`.
 * Bytes run left to right in file order; integers are little-endian:
 *
 * @verbatim
 *   0                   1                   2                   3
 *   0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1
 *  +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *  |                  magic = 0x52434647 ("RCFG")                  |
 *  +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *  |            version            |          payload_size         |
 *  +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *  |                     crc32 (of the payload)                    |
 *  +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *  |                                                               |
 *  ~               DeviceConfig (payload_size bytes)               ~
 *  |                                                               |
 *  +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 * @endverbatim
 *
 * The layout is append-only, so firmware older or newer than the record can
 * read it, which an update followed by a rollback needs. `payload_size` says
 * how much the writer knew:
 *
 * | Payload                                    | `out` after `load()`                 | Returns |
 * | ------------------------------------------ | ------------------------------------ | ------- |
 * | shorter than `DeviceConfig`                | stored fields, defaults for the rest | `true`  |
 * | the same size                              | every field                          | `true`  |
 * | longer, up to `kMaxDeviceConfigPayload`    | the fields this build knows          | `true`  |
 * | missing, damaged, or of an unknown version | defaults                             | `false` |
 *
 * To add a field:
 * - Append it after `reserved`. Never move, resize, or reuse a field.
 * - Give it a default that means "as before the field existed": every record
 *   already stored loads with that default.
 * - Leave no padding at the end of the struct (checked at compile time), since
 *   stored padding bytes are indeterminate and a later field would read them.
 * - Keep the version. It names the layout, and changes only for one that
 *   existing firmware must refuse.
 *
 * `store()` writes the fields its own build knows, so storing from older
 * firmware drops the newer ones.
 *
 * The firmware hands `ntp_server` to the network, where SNTP uses it:
 *
 *     if (cfg.ntp_server[0] != 0u) {
 *         network.time.server = rosette::net::make_socket_address_v4(
 *             {cfg.ntp_server[0], cfg.ntp_server[1], cfg.ntp_server[2], cfg.ntp_server[3]},
 *             rosette::net::kNtpServerPort);
 *     }
 *
 * This record is Rosette's own client configuration. Application-specific
 * configuration (per-unit parameters, calibration, and so on) belongs in a
 * `FileStore`, not here.
 */

#pragma once

#include "rosette/storage/volume.hpp"

#include <stddef.h>
#include <stdint.h>

namespace rosette::storage {

/// How the board obtains its IP address.
enum class NetMode : uint8_t {
    static_ip = 0,
    dhcp = 1,
    slaac = 2,
    zeroconf = 3,
};

/// Path of the device configuration record on the storage volume.
inline constexpr char kDeviceConfigPath[] = "/device.cfg";

/// Largest stored payload `load()` accepts, in bytes; `DeviceConfig` never outgrows it.
inline constexpr size_t kMaxDeviceConfigPayload = 512u;

/**
 * @brief Boot-time device configuration.
 *
 * Plain data, safe to copy. Field defaults are the values used when no valid
 * record is stored.
 */
struct DeviceConfig {
    NetMode net_mode = NetMode::dhcp;
    uint8_t static_ip[4] = {0, 0, 0, 0};
    uint8_t static_mask[4] = {255, 255, 255, 0};
    uint8_t static_gw[4] = {0, 0, 0, 0};
    uint8_t static_dns[4] = {8, 8, 8, 8};

    char agent_host[64] = {};        ///< Agent IPv4 literal or hostname; empty means "discover".
    uint16_t agent_port = 8888u;

    uint32_t client_key = 0xA1B2C3D4u;  ///< XRCE client key; set this per-board in production.
    uint16_t domain_id = 0u;
    char node_namespace[32] = {};

    /// NTP server IPv4 address for `NetworkConfig::time.server`; all zero for none.
    uint8_t ntp_server[4] = {0, 0, 0, 0};

    /// Fills the struct to its alignment. Stored records hold any value here: never give it a use.
    uint8_t reserved[2] = {0, 0};
};

/**
 * @brief Loads the stored device configuration, or defaults.
 *
 * Call once at boot, before bring-up. Pass @p path to read a record other than
 * the board's own, such as factory settings kept beside it. The values are
 * what the writer stored, not checked for sense: a record from newer firmware
 * can hold a `NetMode` this build does not name. Needs about 600 bytes of stack.
 *
 * @param[in] volume Mounted storage volume.
 * @param[out] out The stored fields on success, with defaults for any the
 * record does not hold; all defaults otherwise.
 * @param[in] path Absolute path of the record, at most `kMaxPath` characters.
 * @return `true` when a valid stored record was applied; `false` when @p out
 * holds only defaults (no file, not a record, an unknown version, a payload
 * over `kMaxDeviceConfigPayload`, or a CRC failure).
 *
 * Example:
 * @code{.cpp}
 * rosette::storage::Volume volume;
 * rosette::storage::DeviceConfig config;
 * if (!rosette::storage::load(volume, config)
 *     && !rosette::storage::load(volume, config, "/factory.cfg")) {
 *     std::printf("no stored configuration; using defaults\n");
 * }
 * @endcode
 * Full program: examples/storage_demo/main.cpp
 */
bool load(Volume& volume, DeviceConfig& out, const char* path = kDeviceConfigPath) noexcept;

/**
 * @brief Stores the device configuration atomically, replacing any record at @p path.
 *
 * @param[in] volume Mounted storage volume.
 * @param[in] config Configuration to persist.
 * @param[in] path Absolute path of the record, at most `kMaxPath` characters.
 * Its directory must exist (`Volume::make_dir()`).
 * @return `true` when the record was written and is durable; on `false` the
 * record that was at @p path is intact.
 */
bool store(Volume& volume, const DeviceConfig& config,
           const char* path = kDeviceConfigPath) noexcept;

}  // namespace rosette::storage
