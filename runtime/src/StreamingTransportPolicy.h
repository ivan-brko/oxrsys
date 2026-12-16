// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <arpa/inet.h>
#include <cstdint>
#include <netinet/in.h>
#include <optional>
#include <string>
#include <string_view>

namespace oxrsys::streaming_transport
{

// The IPv4 address, in network byte order, that the runtime's UDP sockets bind to, or no value when
// it must not open any. usb_only leaves the USB ADB TCP listeners, which bind to 127.0.0.1.
inline std::optional<in_addr_t> UdpBindAddress(bool usbOnly)
{
    if (usbOnly)
    {
        return std::nullopt;
    }
    return htonl(INADDR_ANY);
}

// usb_adb is the only transport that can do without the network: "auto" opens the USB ADB listeners
// too, but also offers Wi-Fi, and "wifi" and "usb_ncm" need UDP.
inline bool UsbOnlyAllowsTransport(bool usbOnly, std::string_view transport)
{
    return !usbOnly || transport == "usb_adb";
}

inline bool UsbAdbTcpListenersReady(bool controlReady,
                                    bool videoReady,
                                    bool trackingReady,
                                    bool spatialReady,
                                    bool spatialBackendAttached)
{
    return controlReady &&
           videoReady &&
           trackingReady &&
           (!spatialBackendAttached || spatialReady);
}

// OXRSys Home gives the USB network (CDC-NCM) link fixed addresses in 192.168.42.0/24: the Mac
// is 192.168.42.1 and the Quest 192.168.42.2. Clients on it use the WiFi UDP path.
inline bool IsUsbNetworkClientAddress(const std::string& ip)
{
    in_addr addr = {};
    if (inet_pton(AF_INET, ip.c_str(), &addr) != 1)
    {
        return false;
    }
    return (ntohl(addr.s_addr) & 0xFFFFFF00u) == 0xC0A82A00u;
}

} // namespace oxrsys::streaming_transport
