#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/zbus/zbus.h>

#include "zbus_chan.h"
#include "sensor_hub.h"
#include "wifi_manager.h"
#include "device_status.h"
#include "app_fsm.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

int main(void)
{
  int ret;

  ret = device_status_init();
  if(ret) {
    LOG_ERR("Error to initialize status led.");
  }

  ret = sensor_hub_init();
  if(ret) {
    LOG_ERR("Error to initialize sensor hub.");
  }

  ret = wifi_manager_init();
  if(ret) {
    LOG_ERR("Error to initialize wifi manager.");
  }
  
  while (true)
  {
    k_sleep(K_SECONDS(1));
  }

  return 0;
}