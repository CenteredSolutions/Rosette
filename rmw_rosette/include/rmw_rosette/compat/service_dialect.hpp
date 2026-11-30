// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file rmw_rosette/compat/service_dialect.hpp
 * @brief Which service wire dialect a remote participant speaks.
 *
 * A ROS 2 service correlates each reply with its request, and stock
 * middlewares do not all carry that identity the same way. Rosette picks the
 * dialect per remote participant from the vendor ID it announced in SPDP, and
 * this file is the one place that maps vendors to dialects:
 *
 * | Dialect   | Vendors                      | Request identity travels in         |
 * |-----------|------------------------------|-------------------------------------|
 * | `DdsRpc`  | every vendor not listed here | PID_RELATED_SAMPLE_IDENTITY         |
 * | `Cyclone` | Eclipse Cyclone DDS (0x0110) | 16-octet CDR header                 |
 * |           |                              | (compat/cyclone_request_header.hpp) |
 *
 * A received change keeps the dialect it was decided with
 * (PendingChange::dialect): a remote participant can leave between receipt and
 * take, and then its vendor is no longer known.
 *
 * References:
 * - OMG DDS-RPC 1.0 §7.8.2 (related sample identity)
 * - OMG DDSI-RTPS 2.5 §8.3.3.1.3, §9.3.1.5 (vendor ID)
 */

#pragma once

#include "rosette/rtps/participant.hpp"
#include "rosette/rtps/types.hpp"

#include <cstdint>

namespace rmw_rosette {

/// How a service request carries the identity its reply echoes.
enum class ServiceDialect : uint8_t {
    DdsRpc,   ///< OMG DDS-RPC related sample identity in inline QoS.
    Cyclone,  ///< rmw_cyclonedds_cpp's in-payload request header.
};

/**
 * @brief The service dialect a remote participant speaks.
 *
 * @param[in] participant This context's participant; the caller holds the
 *   context lock.
 * @param[in] prefix      GUID prefix of the remote endpoint's participant.
 * @return The dialect the table above assigns to the participant's SPDP
 *   vendor ID; `DdsRpc` for a participant this one does not know.
 */
ServiceDialect service_dialect_of(const rosette::rtps::RTPSParticipant& participant,
                                  const rosette::rtps::GuidPrefix&      prefix) noexcept;

/**
 * @brief Octets a dialect puts at the front of a request or reply CDR body.
 *
 * @return The size of the header that serialize_for_write() reserves and
 *   deserialize_message() skips; 0 when the dialect carries none.
 */
uint32_t service_header_size(ServiceDialect dialect) noexcept;

}  // namespace rmw_rosette
