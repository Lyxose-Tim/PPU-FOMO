#ifndef WIFI_CORE1_CONFIG_H
#define WIFI_CORE1_CONFIG_H

/* WiFi tuning area: change network and transmission parameters here. */
#define WIFI_CORE1_SSID                    "lyxose"
#define WIFI_CORE1_PASSWORD                "12345678"
#define WIFI_CORE1_TRANSPORT               "TCP"
#define WIFI_CORE1_TARGET_IP               "192.168.137.1"
#define WIFI_CORE1_TARGET_PORT             "8086"
#define WIFI_CORE1_LOCAL_PORT              WIFI_SPI_LOCAL_PORT
#define WIFI_CORE1_NO_PROGRESS_RETRIES     (10U)
#define WIFI_CORE1_RETRY_DELAY_MS          (2U)
#define WIFI_CORE1_FRAME_GAP_MS            (2U)

#endif
