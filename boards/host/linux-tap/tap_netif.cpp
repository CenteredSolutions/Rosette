// SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
// SPDX-License-Identifier: Apache-2.0

/**
 * @file boards/host/linux-tap/tap_netif.cpp
 * @brief ports/net/lwip/board_netif.hpp over a Linux TAP device, modelled on an Ethernet MAC.
 *
 * A thread stands in for the MAC's receive DMA and its interrupt: it reads
 * each frame into the next free buffer of a fixed ring and signals the
 * receive event. A frame that finds the ring full is dropped, as an Ethernet
 * MAC drops one with no free descriptor, so a burst the firmware could not
 * absorb is lost here too. ROSETTE_TAP_RX_BUFFERS sizes the ring.
 *
 * References: Linux Documentation/networking/tuntap.rst.
 */

#include <fcntl.h>
#include <linux/if_tun.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "board_config.h"
#include "lwip/etharp.h"
#include "lwip/ethip6.h"
#include "ports/net/lwip/board_netif.hpp"

namespace rosette::net::lwip {
namespace {

namespace pf = rosette::platform;

constexpr std::size_t kFrameBytes = 1514u;

/// A receive buffer; `length` is nonzero while the network task owns it.
struct ReceiveBuffer {
    pbuf_custom pbuf{};
    std::atomic<uint16_t> length{0u};
    uint8_t frame[kFrameBytes];
};

int g_tap = -1;
int g_control = -1;  ///< For interface ioctls.
ifreq g_interface{};
std::array<ReceiveBuffer, ROSETTE_TAP_RX_BUFFERS> g_ring;
std::size_t g_next = 0u;  ///< Oldest buffer, network task's.
std::atomic<pf::Event*> g_receive_event{nullptr};
pf::Thread g_receiver;

void receive_frames(void*) {
    std::size_t slot = 0u;
    for (;;) {
        uint8_t discarded[kFrameBytes];
        const bool free = g_ring[slot].length.load(std::memory_order_acquire) == 0u;
        const ssize_t length = read(g_tap, free ? g_ring[slot].frame : discarded, kFrameBytes);
        if (length <= 0) {
            pf::sleep_ms(10u);  // the interface is down
            continue;
        }

        if (free) {
            g_ring[slot].length.store(static_cast<uint16_t>(length), std::memory_order_release);
            slot = (slot + 1u) % g_ring.size();
        } else {
            std::printf("[tap] receive ring full, frame dropped\n");
        }

        pf::Event* const event = g_receive_event.load();
        if (event != nullptr) {
            event->signal_from_isr();
        }
    }
}

void release_buffer(pbuf* p) {
    reinterpret_cast<ReceiveBuffer*>(p)->length.store(0u, std::memory_order_release);
}

err_t send_frame(netif*, pbuf* p) {
    std::array<uint8_t, kFrameBytes> frame;
    if (p->tot_len > frame.size()) {
        return ERR_BUF;
    }

    const u16_t length = pbuf_copy_partial(p, frame.data(), p->tot_len, 0u);
    return write(g_tap, frame.data(), length) == length ? ERR_OK : ERR_IF;
}

}  // namespace

err_t board_netif_init(netif* netif) noexcept {
    const char* const name = std::getenv("ROSETTE_TAP");
    ifreq request{};
    request.ifr_flags = IFF_TAP | IFF_NO_PI;
    std::snprintf(request.ifr_name, sizeof(request.ifr_name), "%s", name ? name : "rosette0");
    g_tap = open("/dev/net/tun", O_RDWR | O_CLOEXEC);
    if (g_tap < 0 || ioctl(g_tap, TUNSETIFF, &request) != 0) {
        std::perror("[tap] cannot open the TAP device");
        return ERR_IF;
    }

    g_interface = request;
    g_control = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);

    // A locally administered address that differs from one process to the next.
    const uint32_t id = pf::boot_nonce();
    const u8_t mac[6] = {0x02,
                         0x54,
                         0x41,
                         static_cast<u8_t>(id >> 16),
                         static_cast<u8_t>(id >> 8),
                         static_cast<u8_t>(id)};
    std::memcpy(netif->hwaddr, mac, sizeof(mac));
    netif->hwaddr_len = sizeof(mac);
    netif->mtu = 1500u;
    netif->name[0] = 't';
    netif->name[1] = 'p';
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP
                   | NETIF_FLAG_MLD6;
    netif->output = &etharp_output;
    netif->output_ip6 = &ethip6_output;
    netif->linkoutput = &send_frame;
    return g_receiver.start(&receive_frames, nullptr, "tap-rx") ? ERR_OK : ERR_IF;
}

bool board_netif_poll(netif* netif) noexcept {
    for (std::size_t i = 0u; i < g_ring.size(); ++i) {
        ReceiveBuffer& buffer = g_ring[g_next];
        const uint16_t length = buffer.length.load(std::memory_order_acquire);
        if (length == 0u) {
            return false;
        }

        g_next = (g_next + 1u) % g_ring.size();
        buffer.pbuf.custom_free_function = &release_buffer;
        pbuf* const p = pbuf_alloced_custom(PBUF_RAW, length, PBUF_REF, &buffer.pbuf, buffer.frame,
                                            sizeof(buffer.frame));
        if (netif->input(p, netif) != ERR_OK) {
            pbuf_free(p);
        }
    }

    return true;
}

/// @brief The host interface's state, so `ip link set <tap> down` unplugs the board's cable.
bool board_netif_link_up() noexcept {
    ifreq request = g_interface;
    return ioctl(g_control, SIOCGIFFLAGS, &request) == 0 && (request.ifr_flags & IFF_UP) != 0;
}

void board_netif_set_receive_event(pf::Event* event) noexcept {
    g_receive_event.store(event);
}

}  // namespace rosette::net::lwip
