// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file spdp_test_support.hpp
 * @brief SPDP announcements for the SPDP reader's spec tests.
 */

#pragma once

#include "spec_test_common.hpp"

#include "rosette/rtps/spdp.hpp"

#include <string.h>
#include <initializer_list>
#include <vector>

namespace spec_test {
namespace spdp_support {

/// An SPDP announcement listing `metas` as metatraffic unicast and `users` as
/// default unicast locators, in that order.
inline bool build_announcement(const GuidPrefix& gp, std::initializer_list<Locator> metas,
                               std::initializer_list<Locator> users, std::vector<Octet>& out) {
    Octet buf[768] = {};
    uint32_t off = 4u;
    const uint16_t rep[2] = {0x0003u, 0x0000u};
    memcpy(buf, rep, 4u);
    Octet guid[16] = {};
    memcpy(guid, gp.value, 12u);
    guid[15] = 0xC1u;
    if (!plcdr_write_param(buf, sizeof(buf), off, pid::PARTICIPANT_GUID, guid, 16u)) {
        return false;
    }

    for (const Locator& l : metas) {
        if (!plcdr_write_param(buf, sizeof(buf), off, pid::METATRAFFIC_UNICAST_LOCATOR, &l, 24u)) {
            return false;
        }
    }

    for (const Locator& l : users) {
        if (!plcdr_write_param(buf, sizeof(buf), off, pid::DEFAULT_UNICAST_LOCATOR, &l, 24u)) {
            return false;
        }
    }

    if (!plcdr_write_sentinel(buf, sizeof(buf), off)) {
        return false;
    }

    out.assign(buf, buf + off);
    return true;
}

/// An SPDP announcement from `guid_prefix` with a lease of `lease_seconds`
/// and one metatraffic and one default locator at 192.168.1.100.
inline bool build_payload_for_peer(const GuidPrefix& guid_prefix, uint32_t lease_seconds,
                                   std::vector<Octet>& out) {
    Octet buf[512] = {};
    uint32_t off = 0;

    const uint16_t rep_id = 0x0003u;
    const uint16_t rep_opt = 0x0000u;
    memcpy(buf + off, &rep_id, 2u);
    off += 2u;
    memcpy(buf + off, &rep_opt, 2u);
    off += 2u;

    Octet guid[16] = {};
    memcpy(guid, guid_prefix.value, 12u);
    guid[12] = 0x00u;
    guid[13] = 0x00u;
    guid[14] = 0x01u;
    guid[15] = 0xC1u;
    if (!plcdr_write_param(buf, sizeof(buf), off, pid::PARTICIPANT_GUID, guid, 16u)) {
        return false;
    }

    const Octet pv[2] = {PROTOCOLVERSION_2_5.major, PROTOCOLVERSION_2_5.minor};
    if (!plcdr_write_param(buf, sizeof(buf), off, pid::PROTOCOL_VERSION, pv, 2u)) {
        return false;
    }

    if (!plcdr_write_param(buf, sizeof(buf), off, pid::VENDOR_ID, VENDORID_THIS_IMPL.vendorId,
                           2u)) {
        return false;
    }

    const uint32_t lease[2] = {lease_seconds, 0u};
    if (!plcdr_write_param(buf, sizeof(buf), off, pid::PARTICIPANT_LEASE_DURATION, lease, 8u)) {
        return false;
    }

    const Locator meta = make_udpv4_locator(0xC0A80164u, 7410u);
    if (!plcdr_write_param(buf, sizeof(buf), off, pid::METATRAFFIC_UNICAST_LOCATOR, &meta, 24u)) {
        return false;
    }

    const Locator user = make_udpv4_locator(0xC0A80164u, 7411u);
    if (!plcdr_write_param(buf, sizeof(buf), off, pid::DEFAULT_UNICAST_LOCATOR, &user, 24u)) {
        return false;
    }

    if (!plcdr_write_sentinel(buf, sizeof(buf), off)) {
        return false;
    }

    out.assign(buf, buf + off);
    return true;
}

}  // namespace spdp_support
}  // namespace spec_test
