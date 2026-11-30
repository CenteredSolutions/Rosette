// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file service_dialect.cpp
 * @brief Maps a remote participant's vendor to its service dialect.
 */

#include "rmw_rosette/compat/service_dialect.hpp"

#include "rmw_rosette/compat/cyclone_request_header.hpp"

namespace rtps = rosette::rtps;

namespace rmw_rosette {

ServiceDialect service_dialect_of(const rtps::RTPSParticipant& participant,
                                  const rtps::GuidPrefix&      prefix) noexcept {
    if (participant.peer_vendor_id(prefix) == rtps::VENDORID_ECLIPSE_CYCLONE) {
        return ServiceDialect::Cyclone;
    }

    return ServiceDialect::DdsRpc;
}

uint32_t service_header_size(ServiceDialect dialect) noexcept {
    switch (dialect) {
        case ServiceDialect::Cyclone:
            return kCycloneRequestHeaderSize;
        case ServiceDialect::DdsRpc:
            break;
    }

    return 0u;
}

}  // namespace rmw_rosette
