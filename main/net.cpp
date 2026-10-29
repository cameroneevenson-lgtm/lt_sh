#include "net.h"

#include <atomic>
#include <cstdio>

#include "esp_eth.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "jsonw.h"
#include "sdkconfig.h"
#include "settings.h"

namespace lt::net {

namespace {
const char* TAG = "net";

esp_eth_handle_t g_eth = nullptr;
esp_netif_t* g_netif = nullptr;
std::atomic<bool> g_started{false};
std::atomic<bool> g_link{false};
std::atomic<bool> g_up{false};
std::atomic<uint32_t> g_ip{0};
std::atomic<uint32_t> g_mask{0};  // network byte order, as g_ip
std::atomic<int> g_speed{0};     // Mbit/s while linked
std::atomic<bool> g_full{false};
std::atomic<uint32_t> g_link_changes{0};
std::atomic<uint32_t> g_dhcp_count{0};
uint8_t g_mac[6] = {};

void on_eth(void*, esp_event_base_t, int32_t id, void* data) {
    switch (id) {
        case ETHERNET_EVENT_CONNECTED: {
            esp_eth_handle_t h = *static_cast<esp_eth_handle_t*>(data);
            eth_speed_t speed = ETH_SPEED_10M;
            eth_duplex_t duplex = ETH_DUPLEX_HALF;
            esp_eth_ioctl(h, ETH_CMD_G_SPEED, &speed);
            esp_eth_ioctl(h, ETH_CMD_G_DUPLEX_MODE, &duplex);
            g_speed = speed == ETH_SPEED_100M ? 100 : 10;
            g_full = duplex == ETH_DUPLEX_FULL;
            g_link = true;
            ++g_link_changes;
            ESP_LOGI(TAG, "link up, %d Mbit/s %s duplex", g_speed.load(), g_full ? "full" : "half");
            break;
        }
        case ETHERNET_EVENT_DISCONNECTED:
            g_link = false;
            g_up = false;
            g_speed = 0;
            ++g_link_changes;
            ESP_LOGW(TAG, "link down");
            break;
        case ETHERNET_EVENT_START:
            ESP_LOGI(TAG, "ethernet started");
            break;
        case ETHERNET_EVENT_STOP:
            ESP_LOGW(TAG, "ethernet stopped");
            break;
        default:
            break;
    }
}

void on_ip(void*, esp_event_base_t, int32_t id, void* data) {
    if (id != IP_EVENT_ETH_GOT_IP) return;
    const auto* ev = static_cast<const ip_event_got_ip_t*>(data);
    g_mask = ev->ip_info.netmask.addr;
    g_ip = ev->ip_info.ip.addr;
    g_up = true;
    ++g_dhcp_count;
    // The line Cameron reads off the console after a USB-C flash.
    ESP_LOGI(TAG, "IP " IPSTR "  (http://" IPSTR "/status)", IP2STR(&ev->ip_info.ip), IP2STR(&ev->ip_info.ip));
}
}  // namespace

bool start() {
    const Pins& p = pins();
    if (p.eth_clk_in != CONFIG_ETH_RMII_CLK_IN_GPIO) {
        ESP_LOGE(TAG, "RMII clock pin %d in settings vs %d in sdkconfig", p.eth_clk_in, CONFIG_ETH_RMII_CLK_IN_GPIO);
    }
    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    esp_netif_config_t ncfg = ESP_NETIF_DEFAULT_ETH();
    g_netif = esp_netif_new(&ncfg);

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    mac_cfg.rx_task_stack_size = 2048;  // emac_rx: 868 B used of the default 4096 (measured 2026-10-29, DDP at 200 fps)
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.smi_gpio.mdc_num = p.eth_mdc;
    emac_cfg.smi_gpio.mdio_num = p.eth_mdio;
    emac_cfg.interface = EMAC_DATA_INTERFACE_RMII;
    emac_cfg.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;  // 50 MHz from the board's oscillator ...
    emac_cfg.clock_config.rmii.clock_gpio = static_cast<emac_rmii_clock_gpio_t>(p.eth_clk_in);  // ... into GPIO 0

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = p.eth_phy_addr;
    // WLED drives this line high as "eth_power" before ETH.begin. The IDF pulses it low, then leaves it high,
    // BEFORE the EMAC init (esp_eth_driver_install), which needs the 50 MHz clock running: right whether the
    // line is the LAN8720's nRST (active low) or the oscillator's enable. 150 us low as WLED documents for
    // the LAN8720 (>= 100 us); 10 ms afterwards for the oscillator and the PHY to settle.
    phy_cfg.reset_gpio_num = p.eth_power;
    phy_cfg.hw_reset_assert_time_us = 150;
    phy_cfg.post_hw_reset_delay_ms = 10;

    esp_eth_mac_t* mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    esp_eth_phy_t* phy = esp_eth_phy_new_lan87xx(&phy_cfg);
    if (mac == nullptr || phy == nullptr) {
        ESP_LOGE(TAG, "EMAC or LAN87xx PHY object could not be created");
        return false;
    }
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    err = esp_eth_driver_install(&eth_cfg, &g_eth);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_eth_driver_install: %s (no RMII clock on GPIO %d, or no PHY at address %d?)",
                 esp_err_to_name(err), p.eth_clk_in, p.eth_phy_addr);
        mac->del(mac);
        phy->del(phy);
        g_eth = nullptr;
        return false;
    }
    esp_read_mac(g_mac, ESP_MAC_ETH);
    esp_netif_attach(g_netif, esp_eth_new_netif_glue(g_eth));
    esp_netif_set_hostname(g_netif, CONFIG_LWIP_LOCAL_HOSTNAME);
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &on_eth, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &on_ip, nullptr));
    err = esp_eth_start(g_eth);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_eth_start: %s", esp_err_to_name(err));
        return false;
    }
    g_started = true;
    ESP_LOGI(TAG, "LAN8720 addr %d, MDC %d, MDIO %d, power/reset %d, RMII clock in GPIO %d; MAC " MACSTR,
             p.eth_phy_addr, p.eth_mdc, p.eth_mdio, p.eth_power, p.eth_clk_in, MAC2STR(g_mac));
    return true;
}

bool up() { return g_up; }

bool on_local_subnet(uint32_t addr) {
    const uint32_t ip = g_ip.load(std::memory_order_relaxed);
    const uint32_t mask = g_mask.load(std::memory_order_relaxed);
    return g_up && ip != 0 && mask != 0 && (addr & mask) == (ip & mask);
}

void ip_str(char* out, int n) {
    esp_ip4_addr_t a;
    a.addr = g_ip;
    snprintf(out, static_cast<size_t>(n), IPSTR, IP2STR(&a));
}

void status_json(JsonW& j) {
    char ip[16];
    ip_str(ip, sizeof ip);
    char mac[18];
    snprintf(mac, sizeof mac, MACSTR, MAC2STR(g_mac));
    j.obj("net");
    j.kv("driver", g_started ? "running" : "failed");
    j.kv("link", g_link.load());
    j.kv("speed_mbps", g_speed.load());
    j.kv("full_duplex", g_full.load());
    j.kv("ip", ip);
    j.kv("mac", mac);
    j.kv("hostname", CONFIG_LWIP_LOCAL_HOSTNAME);
    j.kv("link_changes", static_cast<unsigned long>(g_link_changes.load()));
    j.kv("dhcp_leases", static_cast<unsigned long>(g_dhcp_count.load()));
    j.end_obj();
}

}  // namespace lt::net
