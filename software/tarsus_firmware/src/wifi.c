/* Wi-Fi station with the networks stored over USB: wifi cred add -s "<name>" -k 1 -p "<password>" */
#include <esp_wifi.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/wifi_mgmt.h>
#include "board.h"

LOG_MODULE_REGISTER(wifi_link);

static int64_t asked;

static void ask(void)
{
    asked = k_uptime_get();
    int e = net_mgmt(NET_REQUEST_WIFI_CONNECT_STORED, net_if_get_wifi_sta(), NULL, 0);
    if (e && e != -EALREADY) LOG_WRN("no Wi-Fi yet (%d). Networks are stored with \"wifi cred add\"", e);
}

void board_network_start(void) { k_msleep(500); ask(); }

bool board_network_up(void)
{
    static bool was_up;
    struct net_if *i = net_if_get_wifi_sta();
    const bool up = i && net_if_is_up(i) && net_if_ipv4_get_global_addr(i, NET_ADDR_PREFERRED);
    if (up && !was_up) esp_wifi_set_ps(WIFI_PS_NONE);       /* power saving adds tenths of a second of delay */
    if (!up && k_uptime_get() - asked > 15000) ask();
    was_up = up;
    return up;
}

bool board_gateway(char *out, int size)
{
    struct net_if *i = net_if_get_wifi_sta();
    if (!i || !i->config.ip.ipv4) return false;
    const struct net_in_addr gw = i->config.ip.ipv4->gw;
    return gw.s_addr && net_addr_ntop(NET_AF_INET, &gw, out, size);
}
