// Ethernet: the internal EMAC + LAN8720 over RMII with the board's pins (settings.cpp), DHCP, hostname lt-sh.
// The show never depends on it: a failed bring-up or no link is reported and everything else runs.
#pragma once

#include <cstdint>

namespace lt {

class JsonW;

namespace net {

// Installs the driver and starts it; false if the EMAC/PHY could not be brought up.
bool start();
bool up();         // got an IPv4 address
void ip_str(char* out, int n);  // "0.0.0.0" until DHCP answers
void status_json(JsonW& j);

}  // namespace net
}  // namespace lt
