/*
 * Modem Manager: Persistent USB RNDIS + Dedicated UART1 AT Management + GNSS History
 *
 * Hardware (Waveshare ESP32-S3-SIM7670G-4G):
 *  - Native USB Host (GPIO19/20) -> SIM7670G USB RNDIS (Ethernet/DHCP data channel)
 *  - Dedicated UART1 (TX=GPIO18, RX=GPIO17, DTR=GPIO45, RI=GPIO40 via TXB0104)
 *    -> SIM7670G Main UART (permanent AT command & GNSS management channel)
 *  - GPIO33 -> VVBAT MOSFET via FDC6333C M2A/M2B (HIGH = modem ON, LOW = OFF)
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MODEM_MAX_LOCATION_HISTORY 200
#define MODEM_MAX_SMS_LIST         30
#define MODEM_MAX_USB_DEVICES      4
#define MODEM_MAX_USB_INTERFACES   12
#define MODEM_MAX_USB_ENDPOINTS    4

typedef struct {
    uint8_t addr;           /* bEndpointAddress (bit 7: 1=IN, 0=OUT) */
    uint8_t attr;           /* bmAttributes (bits 0..1: 0=Ctrl, 1=Iso, 2=Bulk, 3=Intr) */
    uint16_t max_pkt_size;  /* wMaxPacketSize */
} modem_usb_ep_info_t;

typedef struct {
    uint8_t intf_num;       /* bInterfaceNumber */
    uint8_t alt_setting;    /* bAlternateSetting */
    uint8_t intf_class;     /* bInterfaceClass */
    uint8_t intf_subclass;  /* bInterfaceSubClass */
    uint8_t intf_protocol;  /* bInterfaceProtocol */
    uint8_t num_endpoints;
    modem_usb_ep_info_t endpoints[MODEM_MAX_USB_ENDPOINTS];
} modem_usb_intf_info_t;

typedef struct {
    bool connected;
    uint8_t dev_addr;
    uint16_t vid;
    uint16_t pid;
    uint16_t bcd_usb;
    uint16_t bcd_device;
    uint8_t dev_class;
    uint8_t dev_subclass;
    uint8_t dev_protocol;
    uint8_t num_configs;
    bool matched_modem;
    int matched_ppp_itf;
    char matched_name[48];
    uint8_t num_interfaces;
    modem_usb_intf_info_t interfaces[MODEM_MAX_USB_INTERFACES];
} modem_usb_dev_info_t;

typedef struct {
    uint16_t vid;
    uint16_t pid;
    int modem_itf_num;
    char name[48];
} modem_usb_supported_id_t;

typedef enum {
    MODEM_PPP_STATE_DISCONNECTED = 0,
    MODEM_PPP_STATE_CONNECTING,
    MODEM_PPP_STATE_CONNECTED,
    MODEM_PPP_STATE_RECONNECTING,
    MODEM_PPP_STATE_ERROR,
} modem_ppp_state_t;

typedef struct {
    bool pdp_enable;
    char apn[64];
    uint8_t apn_auth;       /* 0 = None, 1 = PAP, 2 = CHAP */
    char apn_user[32];
    char apn_pass[32];
    bool auto_reconnect;
    bool gnss_enable;
    uint32_t gps_poll_interval_sec;
    uint32_t gps_history_limit;
} modem_settings_t;

typedef struct {
    modem_ppp_state_t ppp_state;
    bool usb_connected;
    bool uart_ready;
    char ip[16];
    char netmask[16];
    char gateway[16];
    char dns1[16];
    char dns2[16];
    uint32_t ppp_uptime_sec;
    uint32_t reconnect_count;
    char last_disconnect_reason[64];

    /* Cellular telemetry from UART1 AT channel */
    int rssi;          /* 0-31, 99 = unknown (AT+CSQ) */
    int rssi_dbm;      /* -113 to -51 dBm, 0 if unknown */
    int ber;           /* 0-7, 99 = unknown */
    int signal_pct;    /* 0-100% */
    int cereg_stat;    /* EPS registration (AT+CEREG?): 0..5, 6, 11 */
    int cgreg_stat;    /* GPRS registration (AT+CGREG?): 0..5, 6, 11 */
    int cgatt_state;   /* Packet domain attach (AT+CGATT?): 0 or 1 */
    int pdp_active;    /* PDP context 1 active (AT+CGACT?): 0 or 1 */
    int cfun_mode;     /* Modem functionality (AT+CFUN?): 0=min, 1=full, 4=flight, -1=unknown */
    bool flight_mode;  /* True when AT+CFUN=4 (cellular RF off, GNSS active) */
    char operator_name[48];
    char access_tech[48]; /* from AT+CPSI? e.g. LTE (EUTRAN-BAND3) */
    char cnsmod_mode[24]; /* from AT+CNSMOD? e.g. LTE, GSM */
    char active_apn[64];  /* from AT+CGDCONT? */
    char pdp_ip[40];      /* from AT+CGPADDR */
    char band[32];        /* LTE/GSM band from AT+CPSI? */
    int rsrp_dbm;         /* LTE RSRP in dBm */
    float rsrq_db;        /* LTE RSRQ in dB */
    bool has_lte_metrics;
    char cpsi_raw[128];   /* Raw +CPSI line */
    char sim_status[32];

    /* Static modem identification */
    char manufacturer[32];
    char model[32];
    char revision[48];
    char imei[24];
    char imsi[24];
    char iccid[24];       /* from AT+CICCID */

    /* Data usage & routing diagnostics (from LwIP) */
    bool stats_available;
    uint64_t rx_bytes;
    uint64_t tx_bytes;
    uint64_t rx_packets;
    uint64_t tx_packets;
    char default_netif[8];
    bool ap_napt_enabled;
    uint32_t ip_fw;
    uint32_t ip_rterr;
    uint32_t ip_drop;
} modem_status_t;

typedef struct {
    bool valid;
    double latitude;
    double longitude;
    float altitude_m;
    float speed_knots;
    float course_deg;
    char date[16];      /* DDMMYY */
    char utc_time[16];  /* HHMMSS.S */
    uint32_t uptime_sec;
    /* Fix quality & satellite counts from AT+CGNSSINFO */
    int fix_mode;       /* 0 = no fix, 2 = 2D fix, 3 = 3D fix */
    int gps_svs;
    int glonass_svs;
    int beidou_svs;
    int galileo_svs;
    float pdop;
    float hdop;
    float vdop;
} modem_location_t;

typedef struct {
    bool success;
    char target[64];
    char resolved_ip[16];
    uint32_t sent;
    uint32_t received;
    uint32_t min_ms;
    uint32_t avg_ms;
    uint32_t max_ms;
    float loss_pct;
} modem_ping_result_t;

typedef struct {
    int index;
    char status[24];     /* e.g. "REC UNREAD", "REC READ", "STO SENT" */
    char sender[32];     /* phone number */
    char timestamp[32];  /* SCTS timestamp */
    char body[256];      /* text content */
} modem_sms_t;

typedef struct {
    char mem[8];         /* e.g. "SM" or "ME" */
    int used;
    int total;
} modem_sms_storage_t;

/**
 * @brief Initialize modem power, dedicated UART1 AT interface, USB PPP, and watchdog tasks.
 */
esp_err_t modem_manager_init(void);

/**
 * @brief Send an AT command over the dedicated UART1 channel (does NOT interrupt USB PPP).
 *
 * @param cmd           AT command string (without trailing CR/LF)
 * @param resp_buf      Output buffer for modem response
 * @param resp_buf_len  Size of output buffer
 * @param timeout_ms    Timeout in milliseconds
 * @param elapsed_ms    Optional output for command round-trip duration in ms
 * @return ESP_OK if "OK" received, ESP_FAIL if "ERROR" received, ESP_ERR_TIMEOUT on timeout
 */
esp_err_t modem_manager_send_at(const char *cmd, char *resp_buf, size_t resp_buf_len,
                                uint32_t timeout_ms, uint32_t *elapsed_ms);

/**
 * @brief Get a thread-safe snapshot of current PPP, cellular, modem, and traffic status.
 */
void modem_manager_get_status(modem_status_t *out_status);

/**
 * @brief Get string name for a PPP state enum value.
 */
const char *modem_manager_ppp_state_str(modem_ppp_state_t state);

/**
 * @brief Get human-readable string for AT+CGREG / AT+CEREG registration stat code.
 */
const char *modem_manager_reg_stat_str(int stat);

/**
 * @brief List stored SMS messages and storage capacity via UART1 (AT+CMGF=1, AT+CPMS?, AT+CMGL="ALL").
 */
esp_err_t modem_manager_sms_list(modem_sms_t *out_list, size_t max_count, size_t *out_count,
                                 modem_sms_storage_t *out_storage);

/**
 * @brief Send a text-mode SMS message via UART1 (AT+CMGF=1, AT+CMGS="<recipient>" + body + 0x1A).
 */
esp_err_t modem_manager_sms_send(const char *recipient, const char *message, int *out_mr,
                                 char *err_buf, size_t err_len);

/**
 * @brief Delete a single SMS by storage index (AT+CMGD=<index>) or all SMS (AT+CMGD=1,4).
 */
esp_err_t modem_manager_sms_delete(int index, bool delete_all);

/**
 * @brief Get the current/latest GNSS fix and whether GNSS is powered on.
 */
void modem_manager_get_current_location(modem_location_t *out_loc, bool *out_gnss_powered);

/**
 * @brief Copy recent GNSS location history (oldest to newest, up to configured limit).
 *
 * @param out_array   Caller-allocated array of modem_location_t
 * @param max_items   Capacity of out_array
 * @return Number of records copied
 */
size_t modem_manager_get_location_history(modem_location_t *out_array, size_t max_items);

/**
 * @brief Clear stored GNSS location history.
 */
void modem_manager_clear_location_history(void);

/**
 * @brief Load current modem settings (NVS-backed).
 */
void modem_manager_get_settings(modem_settings_t *out_settings);

/**
 * @brief Save modem settings to NVS and apply runtime-changeable options.
 *        Changing APN/PDP triggers a PPP reconnect.
 */
esp_err_t modem_manager_set_settings(const modem_settings_t *settings);

/**
 * @brief Request an immediate graceful PPP reconnection.
 */
esp_err_t modem_manager_request_ppp_reconnect(void);

/**
 * @brief Reset the 4G modem (AT+CFUN=1,1 or hardware VVBAT power cycle).
 */
esp_err_t modem_manager_reset_modem(bool hard_power_cycle);

/**
 * @brief Switch modem between Flight Mode (AT+CFUN=4, cellular RF off, GNSS active)
 *        and Normal Operation (AT+CFUN=1). Suppresses RNDIS auto-reconnect while in flight mode.
 */
esp_err_t modem_manager_set_flight_mode(bool enable);

/**
 * @brief Gracefully shut down the SIM7670G before cutting VVBAT (per Hardware Design Section 3.2.2):
 *        sends AT+CPOF, waits 2.5s (Toff >= 2s) for flash flush & PMU power-off, then drives GPIO33 LOW.
 */
void modem_manager_safe_power_off(void);

/**
 * @brief Return true when UART1 AT link is synced, modem is not in flight mode, and LTE packet domain is attached.
 */
bool modem_manager_is_cellular_data_ready(void);

/**
 * @brief Perform an HTTP/HTTPS POST of a JSON payload directly through the SIM7670G over UART1
 *        (AT+HTTPINIT / AT+HTTPPARA / AT+HTTPDATA / AT+HTTPACTION=1 / AT+HTTPTERM).
 */
esp_err_t modem_manager_http_post(const char *url, const char *api_key,
                                  const char *json_body, size_t body_len,
                                  int *out_http_status);

/**
 * @brief Explicitly flush the modem's NV-stored CID 1 APN (AT+CFUN=0 -> AT+CGDCONT=1,"IP","" -> AT+CFUN=1)
 *        and schedule PPP reconnection. Manual action only (never triggered automatically).
 */
esp_err_t modem_manager_clear_stored_apn(void);

/**
 * @brief Run an ICMP ping connectivity diagnostic against target host or IPv4 address.
 */
esp_err_t modem_manager_run_ping(const char *target, uint32_t count, modem_ping_result_t *out_result);

/**
 * @brief Get currently enumerated USB Host devices (VID, PID, interfaces, endpoints).
 */
size_t modem_manager_get_usb_devices(modem_usb_dev_info_t *out_devs, size_t max_devs);

/**
 * @brief Get the list of supported USB modem VID:PID entries compiled into firmware.
 */
size_t modem_manager_get_supported_usb_ids(modem_usb_supported_id_t *out_ids, size_t max_ids);

/**
 * @brief Get the PPP esp_netif handle (may be NULL while reinitializing).
 */
esp_netif_t *modem_manager_get_ppp_netif(void);

/**
 * @brief Register a callback invoked when PPP gets or loses IP (e.g. for SoftAP NAT/DNS sync).
 */
typedef void (*modem_ppp_ip_cb_t)(bool got_ip, const esp_netif_ip_info_t *ip_info, const esp_netif_dns_info_t *dns_info);
void modem_manager_register_ip_cb(modem_ppp_ip_cb_t cb);

#ifdef __cplusplus
}
#endif
