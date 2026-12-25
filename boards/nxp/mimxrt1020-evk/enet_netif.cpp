// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file boards/nxp/mimxrt1020-evk/enet_netif.cpp
 * @brief The EVK's ENET as lwIP's network interface (ports/net/lwip/board_netif.hpp).
 *
 * The ENET's DMA writes each frame into one of the board's receive buffers,
 * and lwIP reads it there: a pbuf wraps the buffer, and freeing the pbuf
 * posts the buffer back to the ENET. The sockets copy each datagram out
 * before the frame's input() returns, so a buffer is away from the ENET only
 * while lwIP looks at it. A frame to send, headers and payload, is gathered
 * into one of the board's transmit buffers.
 *
 * board_init() has already muxed the RMII pads, started the 50 MHz reference
 * clock, and released the PHY from reset.
 */

#include <array>
#include <cstdint>
#include <cstring>

#include "board.h"
#include "board_config.h"
#include "imxrt_enet_zero_copy_device.hpp"
#include "ksz8081_phy.hpp"
#include "lwip/etharp.h"
#include "lwip/ethip6.h"
#include "ports/net/lwip/board_netif.hpp"

namespace rosette::net::lwip {
namespace {

namespace pf = rosette::platform;
using imxrt::ImxrtEnetZeroCopyDevice;

/// Longest wait for a transmit buffer; a full frame takes 1.2 ms at 10 Mbit/s.
constexpr uint32_t kSendWaitMs = 3u;

/// One frame buffer in the layout the ENET's DMA requires.
struct alignas(ImxrtEnetZeroCopyDevice::kBufferAlignment) FrameBuffer {
    uint8_t region[ImxrtEnetZeroCopyDevice::kBufferBytes];

    uint8_t* frame() noexcept { return region + ImxrtEnetZeroCopyDevice::kFrameOffset; }
};

/// lwIP's handle on a receive buffer; `pbuf` is first, so a pbuf leads back to it.
struct ReceiveBuffer {
    pbuf_custom pbuf;
    FrameBuffer* buffer;
};

// In .bss, which the linker places in the DTCM: not cached, and reachable by the ENET's DMA.
std::array<FrameBuffer, ROSETTE_ENET_RX_BUFFERS> g_rx_frames;
std::array<FrameBuffer, ROSETTE_ENET_TX_BUFFERS> g_tx_frames;
std::array<ReceiveBuffer, ROSETTE_ENET_RX_BUFFERS> g_rx_buffers;
std::array<bool, ROSETTE_ENET_TX_BUFFERS> g_tx_busy;

imxrt::ImxrtEnetZeroCopyRings<ROSETTE_ENET_RX_BUFFERS, ROSETTE_ENET_TX_BUFFERS> g_rings;

ImxrtEnetZeroCopyDevice& enet() noexcept {
    static ImxrtEnetZeroCopyDevice device{
        g_rings, imxrt::ImxrtEnetConfig{ROSETTE_PHY_MDIO_ADDRESS, ROSETTE_ENET_IRQ_PRIORITY,
                                        &imxrt::configure_ksz8081}};
    return device;
}

void repost_buffer(pbuf* p) {
    auto* const receive = reinterpret_cast<ReceiveBuffer*>(p);
    (void)enet().post_receive_buffer(receive->buffer->frame(), receive);
}

/// @brief The index of a transmit buffer the ENET has finished with, or -1 after kSendWaitMs.
int claim_transmit_buffer() noexcept {
    const uint32_t start = pf::monotonic_ms();
    do {
        void* sent = nullptr;
        while (enet().take_sent_frame(sent)) {
            *static_cast<bool*>(sent) = false;
        }

        for (std::size_t i = 0u; i < g_tx_busy.size(); ++i) {
            if (!g_tx_busy[i]) {
                return static_cast<int>(i);
            }
        }
    } while (pf::monotonic_ms() - start <= kSendWaitMs);

    return -1;
}

err_t send_frame(netif*, pbuf* p) {
    if (p->tot_len > enet().max_frame_size()) {
        return ERR_BUF;
    }

    const int index = claim_transmit_buffer();
    if (index < 0) {
        return ERR_BUF;
    }

    uint8_t* const frame = g_tx_frames[index].frame();
    (void)pbuf_copy_partial(p, frame, p->tot_len, 0u);
    g_tx_busy[index] = enet().post_send_frame({frame, p->tot_len, &g_tx_busy[index]});
    return g_tx_busy[index] ? ERR_OK : ERR_IF;
}

/// @brief Opens or closes the ENET's filter for a multicast MAC address.
err_t filter_multicast(const MacAddress& group, netif_mac_filter_action action) noexcept {
    if (action == NETIF_ADD_MAC_FILTER) {
        enet().add_multicast(group);
    } else {
        enet().remove_multicast(group);
    }

    return ERR_OK;
}

/// @brief lwIP's IGMP callback; the group's MAC address is 01:00:5e and 23 bits (RFC 1112 §6.4).
err_t filter_ipv4_group(netif*, const ip4_addr_t* group, netif_mac_filter_action action) {
    return filter_multicast({0x01u, 0x00u, 0x5Eu, static_cast<uint8_t>(ip4_addr2(group) & 0x7Fu),
                             ip4_addr3(group), ip4_addr4(group)},
                            action);
}

/// @brief lwIP's MLD callback; the group's MAC address is 33:33 and 32 bits (RFC 2464 §7).
err_t filter_ipv6_group(netif*, const ip6_addr_t* group, netif_mac_filter_action action) {
    MacAddress mac{0x33u, 0x33u};
    std::memcpy(&mac[2], &group->addr[3], 4u);
    return filter_multicast(mac, action);
}

}  // namespace

err_t board_netif_init(netif* netif) noexcept {
    for (std::size_t i = 0u; i < g_rx_buffers.size(); ++i) {
        g_rx_buffers[i].buffer = &g_rx_frames[i];
        repost_buffer(&g_rx_buffers[i].pbuf.pbuf);
    }

    MacAddress mac{};
    board_get_mac_address(mac.data());
    if (!enet().initialise(mac)) {
        return ERR_IF;
    }

    std::memcpy(netif->hwaddr, mac.data(), mac.size());
    netif->hwaddr_len = static_cast<u8_t>(mac.size());
    netif->mtu = 1500u;
    netif->name[0] = 'e';
    netif->name[1] = 'n';
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP
                   | NETIF_FLAG_MLD6;
    netif->output = &etharp_output;
    netif->output_ip6 = &ethip6_output;
    netif->linkoutput = &send_frame;
    netif_set_igmp_mac_filter(netif, &filter_ipv4_group);
    netif_set_mld_mac_filter(netif, &filter_ipv6_group);
    return ERR_OK;
}

bool board_netif_poll(netif* netif) noexcept {
    for (std::size_t i = 0u; i < g_rx_buffers.size(); ++i) {
        ZeroCopyFrame frame;
        if (!enet().take_received_frame(frame)) {
            return false;
        }

        pbuf_custom& custom = static_cast<ReceiveBuffer*>(frame.owner)->pbuf;
        custom.custom_free_function = &repost_buffer;
        const u16_t length = static_cast<u16_t>(frame.length);
        pbuf* const p =
            pbuf_alloced_custom(PBUF_RAW, length, PBUF_REF, &custom, frame.data, length);
        if (netif->input(p, netif) != ERR_OK) {
            pbuf_free(p);
        }
    }

    return true;
}

bool board_netif_link_up() noexcept {
    return enet().phy_status().link_up;
}

void board_netif_set_receive_event(pf::Event* event) noexcept {
    (void)enet().set_receive_event(event);
}

}  // namespace rosette::net::lwip
