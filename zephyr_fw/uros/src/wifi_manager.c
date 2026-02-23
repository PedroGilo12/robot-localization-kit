#include "wifi_manager.h"

#include <stdio.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/dhcpv4.h>

#include "app_fsm.h"

#define WIFI_MANAGER_STACK_SIZE 4096
#define WIFI_MANAGER_PRIORITY 4

LOG_MODULE_REGISTER(wifi_manager, LOG_LEVEL_DBG);

static void wifi_manager_cb_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
                      struct net_if *iface);
static void wifi_manager_ip_cb_handler(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface);

static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;

int wifi_manager_init(void) {
    int ret = 0;

    struct net_if *iface = net_if_get_default();
    struct wifi_connect_req_params params = {
        .ssid = CONFIG_WIFI_SSID,
        .ssid_length = strlen(CONFIG_WIFI_SSID),
        .psk = CONFIG_WIFI_PASSWORD,
        .psk_length = strlen(CONFIG_WIFI_PASSWORD),
        .channel = WIFI_CHANNEL_ANY,
        .security = WIFI_SECURITY_TYPE_PSK,
    };

    net_if_up(iface);

    net_mgmt_init_event_callback(&wifi_cb, wifi_manager_cb_handler,
                                NET_EVENT_WIFI_CONNECT_RESULT |
                                    NET_EVENT_WIFI_DISCONNECT_RESULT);
    net_mgmt_add_event_callback(&wifi_cb);

    net_mgmt_init_event_callback(&ipv4_cb, wifi_manager_ip_cb_handler, NET_EVENT_IPV4_ADDR_ADD);
    net_mgmt_add_event_callback(&ipv4_cb);

    LOG_INF("Connecting to SSID: %s...", CONFIG_WIFI_SSID);

    ret = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params,
                    sizeof(struct wifi_connect_req_params));
    return ret;
}

static void wifi_manager_cb_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
                      struct net_if *iface)
{
    int err = 0;
    struct app_fsm_evt_data evt = {0};

    if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
        const struct wifi_status *status = (const struct wifi_status *)cb->info;
        
        if (status->status == 0) {
            LOG_INF("Wi-Fi connected!");
            net_dhcpv4_start(iface);
        } else {
            evt.id = APP_FSM_EVENT_DISCONNECT;

            err = zbus_chan_pub(&app_fsm_evt_chan, &evt, K_MSEC(100));
            if (err) {
                LOG_ERR("Falha ao publicar no ZBus: %d", err);
            }
            
            LOG_ERR("Wi-Fi connection failed with status: %d", status->status);
        }
    }   
    else if (mgmt_event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
        LOG_WRN("Wi-Fi disconnected");

        evt.id = APP_FSM_EVENT_DISCONNECT;

        err = zbus_chan_pub(&app_fsm_evt_chan, &evt, K_MSEC(100));
        if (err) {
            LOG_ERR("Falha ao publicar no ZBus: %d", err);
        }
    }
}

static void wifi_manager_ip_cb_handler(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface) {
    struct app_fsm_evt_data evt = {0};
    int err = 0;

    if (event == NET_EVENT_IPV4_ADDR_ADD) {
        LOG_INF("Ipv4 received.");
        evt.id = APP_FSM_EVENT_CONNECT;
        err = zbus_chan_pub(&app_fsm_evt_chan, &evt, K_MSEC(100));
        if (err) {
            LOG_ERR("Falha ao publicar no ZBus: %d", err);
        }
    }
}