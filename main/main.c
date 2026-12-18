// BLE remote for the GP7WCAR toys (HiGoGo app): dump truck and excavator.
//
// The ESP32 finds a toy whose name starts with "GP7WCAR", connects, and sends
// commands to its FFF2 characteristic. Commands are typed into the serial
// monitor (or sent by a program on the PC) as text lines:
//
//   fwd back left right [ms]   drive for ms (default 500; 0 = until "n")
//   bedup beddown [ms]         truck: bed (default 1000 ms)
//   demo                       truck: demo routine
//   dig [ms]                   excavator: bucket digs (default 1000 ms)
//   rotleft rotright [ms]      excavator: rotate (default 500 ms)
//   n                          neutral (stop)
//   frame a b c                send any payload (see protocol below)
//   wnr                        toggle write-without-response (test)
//   meter / target / dc / reset / help
//
// Pulse timing: the toy starts moving when the command arrives, but the next
// write (the neutral) can only go out after the toy has acknowledged the
// previous one. So the hold time is counted from that acknowledgement, not
// from queueing the command, and a short connection interval is requested so
// acknowledgements come back quickly. Each timed command ends with a line
// "pulse <ms>: ack <a> ms, ran <r> ms" (ran = drive ack to neutral ack).
//
// Protocol (decoded from the HiGoGo app, verified on both toys):
//   5A 6B 02 00 04 | 02 b6 b7 b8 | checksum = sum of all previous bytes (low 8 bits)
//   neutral 01 00 00. Drive group b6 = 01: each bit of b7 is one function
//   (01 fwd, 02 back, 04 left, 08 right, 10 dig, 40 rotate right), b8 is ignored.
//   Special group: 04 10 00 demo, 08 20 00 bed down / rotate left,
//   10 40 00 bed up / rotate right.
// The app sends a command on press and neutral on release; the toy keeps
// moving until neutral arrives, so every timed command here ends with neutral.
//
// The full research version (relay that logs the app's commands, frame sweeps)
// is kept in extras/relay_and_search_tools_main.c.

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"

static const char *TAG = "toy";

static char name_prefix[24] = "GP7WCAR";   // change at run time with "target <prefix>"

static const ble_uuid16_t SVC_UUID    = BLE_UUID16_INIT(0xFFF0);
static const ble_uuid16_t NOTIFY_UUID = BLE_UUID16_INIT(0xFFF1);
static const ble_uuid16_t WRITE_UUID  = BLE_UUID16_INIT(0xFFF2);
#define CCCD_UUID16         0x2902

#define LINK_RECOVER_MS     30000   // restart the scan after this long without a working link
#define WRITE_TIMEOUT_MS    2000
#define ACK_GRACE_MS        500     // neutral anyway if a timed command is not acknowledged by then

// Requested connection: 7.5-15 ms interval (default would be 30-50 ms), no
// peripheral latency, 4 s supervision timeout (the link is weak).
static const struct ble_gap_conn_params conn_params = {
    .scan_itvl = 0x10, .scan_window = 0x10,
    .itvl_min = 6, .itvl_max = 12,          // units of 1.25 ms
    .latency = 0, .supervision_timeout = 400,  // units of 10 ms
};

// ------------------------------------------------------------------ state
static uint8_t own_addr_type;
static volatile uint16_t conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t svc_start, svc_end, h_notify, h_write, h_cccd;
static uint8_t write_props;
static volatile bool ready;             // connected, FFF2 known: commands can be sent
static volatile bool connecting;
static volatile bool meter;             // "meter": print signal strength, don't connect
static volatile TickType_t link_progress;
static volatile TickType_t release_at;  // when to send neutral after a timed command (0 = never)
static int writes_pending;              // writes not yet acknowledged by the toy
static volatile bool no_rsp;            // "wnr": use write-without-response
// Timed pulse bookkeeping, for the "pulse" report line.
static volatile int pulse_hold;         // hold of the last acknowledged timed command
static volatile TickType_t pulse_sent, pulse_ack;

static void start_scan(void);
static int gap_event(struct ble_gap_event *ev, void *arg);

// ------------------------------------------------------------------ commands
typedef struct {
    const char *name;
    uint8_t b6, b7, b8;
    int default_ms;         // neutral is sent after this long (0 = stays until "n")
} ctrl_t;

static const ctrl_t controls[] = {
    // both toys
    { "fwd",      0x01, 0x01, 0x01, 500 },
    { "back",     0x01, 0x02, 0x02, 500 },
    { "left",     0x01, 0x04, 0x03, 500 },
    { "right",    0x01, 0x08, 0x04, 500 },
    // truck
    { "demo",     0x04, 0x10, 0x00, 300 },
    { "beddown",  0x08, 0x20, 0x00, 1000 },
    { "bedup",    0x10, 0x40, 0x00, 1000 },
    // excavator
    { "dig",      0x01, 0x10, 0x05, 1000 },
    { "rotleft",  0x08, 0x20, 0x00, 500 },
    { "rotright", 0x10, 0x40, 0x00, 500 },
};
#define NCONTROLS (int)(sizeof(controls) / sizeof(controls[0]))

// ------------------------------------------------------------------ writing to the toy
// What a write is, passed to on_write: hold ms (> 0) for a timed command,
// TAG_END for the neutral that ends one, 0 for anything else.
#define TAG_END     (-1)

static int on_write(uint16_t c, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    TickType_t now = xTaskGetTickCount();
    int tag = (int)(intptr_t)arg;
    if (tag > 0) {
        // Count the hold from here: the toy has the command and is moving.
        pulse_hold = tag;
        pulse_ack = now;
        TickType_t t = now + pdMS_TO_TICKS(tag);
        release_at = t ? t : 1;
    } else if (tag == TAG_END && pulse_hold > 0) {
        printf("  pulse %d: ack %d ms, ran %d ms\n", pulse_hold,
               (int)pdTICKS_TO_MS(pulse_ack - pulse_sent), (int)pdTICKS_TO_MS(now - pulse_ack));
        pulse_hold = 0;
    }
    if (__atomic_load_n(&writes_pending, __ATOMIC_SEQ_CST) > 0) {
        __atomic_sub_fetch(&writes_pending, 1, __ATOMIC_SEQ_CST);
    }
    if (err->status != 0) {
        printf("  write failed: status %d\n", err->status);
    }
    return 0;
}

// Queues one write; returns 0, a NimBLE error, or -1 when not connected.
static int write_rc(const uint8_t *d, int n, int tag)
{
    if (!ready || conn == BLE_HS_CONN_HANDLE_NONE) {
        return -1;
    }
    if (no_rsp || !(write_props & BLE_GATT_CHR_PROP_WRITE)) {
        return ble_gattc_write_no_rsp_flat(conn, h_write, d, (uint16_t)n);
    }
    int rc = ble_gattc_write_flat(conn, h_write, d, (uint16_t)n, on_write, (void *)(intptr_t)tag);
    if (rc == 0) {
        __atomic_add_fetch(&writes_pending, 1, __ATOMIC_SEQ_CST);
    }
    return rc;
}

// Waits until the toy has acknowledged the previous write, so none are dropped.
// Call from the console / control tasks only, never from the BLE host task.
// A new command replaces a running pulse: its neutral timer is cleared when
// the command is queued (not before, so a failed write keeps the old timer).
static bool write_wait(const uint8_t *d, int n, int tag)
{
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(WRITE_TIMEOUT_MS);
    while ((int32_t)(xTaskGetTickCount() - end) < 0) {
        if (!ready) {
            return false;
        }
        if (__atomic_load_n(&writes_pending, __ATOMIC_SEQ_CST) == 0) {
            TickType_t old = release_at;
            release_at = 0;
            if (tag > 0) {
                pulse_hold = 0;
                pulse_sent = xTaskGetTickCount();
            }
            if (write_rc(d, n, tag) == 0) {
                return true;
            }
            if (release_at == 0) release_at = old;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    printf("  the toy did not accept the command within %d ms\n", WRITE_TIMEOUT_MS);
    return false;
}

// Sends 5A 6B 02 00 04 02 b6 b7 b8 + checksum. hold_ms > 0: neutral that much
// after the toy acknowledges it. end_pulse: this neutral ends a timed command.
static bool send_frame(uint8_t b6, uint8_t b7, uint8_t b8, int hold_ms, bool end_pulse, bool print)
{
    uint8_t f[10] = { 0x5A, 0x6B, 0x02, 0x00, 0x04, 0x02, b6, b7, b8, 0 };
    for (int i = 0; i < 9; i++) f[9] += f[i];
    int tag = hold_ms > 0 ? hold_ms : end_pulse ? TAG_END : 0;
    if (!write_wait(f, sizeof(f), tag)) {
        if (!ready) printf("  not connected to a toy yet\n");
        return false;
    }
    if (hold_ms > 0 && release_at == 0) {
        // Without an acknowledgement (write-without-response) count from now;
        // otherwise this is only the fallback in case the ack never comes.
        // (The ack may have arrived meanwhile and set release_at: then keep it.)
        int wait = (no_rsp || !(write_props & BLE_GATT_CHR_PROP_WRITE)) ? hold_ms : hold_ms + ACK_GRACE_MS;
        TickType_t t = xTaskGetTickCount() + pdMS_TO_TICKS(wait);
        if (release_at == 0) release_at = t ? t : 1;
    }
    if (print) {
        printf("  sent");
        for (int i = 0; i < 10; i++) printf(" %02X", f[i]);
        if (hold_ms > 0) printf("   (neutral in %d ms)", hold_ms);
        printf("\n");
    }
    return true;
}

static bool send_ctrl(uint8_t b6, uint8_t b7, uint8_t b8, int hold_ms, bool print)
{
    return send_frame(b6, b7, b8, hold_ms, false, print);
}

static void send_neutral(bool print)
{
    send_ctrl(0x01, 0x00, 0x00, 0, print);
}

// ------------------------------------------------------------------ connection setup
static void set_ready(void)
{
    ready = true;
    ESP_LOGI(TAG, "READY - type help for commands");
}

static int on_subscribed(uint16_t c, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    if (err->status != 0) {
        ESP_LOGW(TAG, "enabling notifications failed (status %d), continuing", err->status);
    }
    set_ready();
    return 0;
}

static void subscribe(uint16_t c)
{
    static const uint8_t enable[2] = { 0x01, 0x00 };
    if (!h_cccd || ble_gattc_write_flat(c, h_cccd, enable, sizeof(enable), on_subscribed, NULL) != 0) {
        set_ready();
    }
}

static int on_dsc(uint16_t c, const struct ble_gatt_error *err, uint16_t chr_val_handle,
                  const struct ble_gatt_dsc *dsc, void *arg)
{
    if (err->status == 0) {
        if (h_cccd == 0 && ble_uuid_u16(&dsc->uuid.u) == CCCD_UUID16) {
            h_cccd = dsc->handle;
        }
        return 0;
    }
    subscribe(c);
    return 0;
}

static int on_chr(uint16_t c, const struct ble_gatt_error *err, const struct ble_gatt_chr *chr, void *arg)
{
    if (err->status == 0) {
        if (ble_uuid_cmp(&chr->uuid.u, &NOTIFY_UUID.u) == 0) h_notify = chr->val_handle;
        if (ble_uuid_cmp(&chr->uuid.u, &WRITE_UUID.u) == 0) {
            h_write = chr->val_handle;
            write_props = chr->properties;
        }
        return 0;
    }
    if (err->status != BLE_HS_EDONE || !h_write) {
        ESP_LOGE(TAG, "FFF2 not found (status %d)", err->status);
        ble_gap_terminate(c, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    if (h_notify) {
        ble_gattc_disc_all_dscs(c, h_notify, svc_end, on_dsc, NULL);
    } else {
        set_ready();
    }
    return 0;
}

static int on_svc(uint16_t c, const struct ble_gatt_error *err, const struct ble_gatt_svc *svc, void *arg)
{
    if (err->status == 0) {
        svc_start = svc->start_handle;
        svc_end = svc->end_handle;
        return 0;
    }
    if (err->status != BLE_HS_EDONE || svc_start == 0) {
        ESP_LOGE(TAG, "service FFF0 not found (status %d)", err->status);
        ble_gap_terminate(c, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    link_progress = xTaskGetTickCount();
    if (svc_end - svc_start == 5) {
        // Known layout of the toys' FFF0 service: +2 FFF1 value, +3 its CCCD,
        // +5 FFF2 value. Skips characteristic discovery, which stalls on weak links.
        h_notify = svc_start + 2;
        h_cccd = svc_start + 3;
        h_write = svc_start + 5;
        write_props = BLE_GATT_CHR_PROP_WRITE;
        subscribe(c);
        return 0;
    }
    ble_gattc_disc_all_chrs(c, svc_start, svc_end, on_chr, NULL);
    return 0;
}

static int on_mtu(uint16_t c, const struct ble_gatt_error *err, uint16_t mtu, void *arg)
{
    // One request at a time: the excavator ignores a request sent while another is pending.
    link_progress = xTaskGetTickCount();
    ble_gattc_disc_svc_by_uuid(c, &SVC_UUID.u, on_svc, NULL);
    return 0;
}

static void reset_link_state(void)
{
    conn = BLE_HS_CONN_HANDLE_NONE;
    ready = false;
    release_at = 0;
    pulse_hold = 0;
    svc_start = svc_end = h_notify = h_write = h_cccd = 0;
    write_props = 0;
    __atomic_store_n(&writes_pending, 0, __ATOMIC_SEQ_CST);
}

// ------------------------------------------------------------------ GAP
static bool name_matches(const struct ble_hs_adv_fields *f)
{
    size_t n = strlen(name_prefix);
    return f->name && f->name_len >= n && memcmp(f->name, name_prefix, n) == 0;
}

static void log_conn_params(uint16_t c, const char *what)
{
    struct ble_gap_conn_desc d;
    if (ble_gap_conn_find(c, &d) == 0) {
        ESP_LOGI(TAG, "%s: interval %.2f ms, latency %d, timeout %d ms", what,
                 d.conn_itvl * 1.25, d.conn_latency, d.supervision_timeout * 10);
    }
}

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_DISC: {
        if (connecting || conn != BLE_HS_CONN_HANDLE_NONE) return 0;
        struct ble_hs_adv_fields f;
        if (ble_hs_adv_parse_fields(&f, ev->disc.data, ev->disc.length_data) != 0 || !name_matches(&f)) {
            return 0;
        }
        if (meter) {
            static TickType_t last;
            TickType_t now = xTaskGetTickCount();
            if (now - last >= pdMS_TO_TICKS(250)) {
                last = now;
                int bars = (ev->disc.rssi + 100) / 5;
                if (bars < 0) bars = 0;
                if (bars > 14) bars = 14;
                printf("meter  %.*s  %4d dBm  %.*s\n", f.name_len, (const char *)f.name, ev->disc.rssi,
                       bars, "##############");
            }
            return 0;
        }
        ESP_LOGI(TAG, "found %.*s, RSSI %d dBm - connecting", f.name_len, (const char *)f.name, ev->disc.rssi);
        connecting = true;
        ble_gap_disc_cancel();
        if (ble_gap_connect(own_addr_type, &ev->disc.addr, 10000, &conn_params, gap_event, NULL) != 0) {
            connecting = false;
            start_scan();
        }
        return 0;
    }

    case BLE_GAP_EVENT_CONNECT:
        connecting = false;
        if (ev->connect.status != 0) {
            ESP_LOGW(TAG, "connection failed (status %d), scanning again", ev->connect.status);
            start_scan();
            return 0;
        }
        reset_link_state();
        conn = ev->connect.conn_handle;
        link_progress = xTaskGetTickCount();
        log_conn_params(conn, "connected");
        if (ble_gattc_exchange_mtu(conn, on_mtu, NULL) != 0) {
            ble_gattc_disc_svc_by_uuid(conn, &SVC_UUID.u, on_svc, NULL);
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "disconnected (reason 0x%03X), scanning again", ev->disconnect.reason);
        reset_link_state();
        start_scan();
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint8_t buf[64];
        uint16_t n = 0;
        ble_hs_mbuf_to_flat(ev->notify_rx.om, buf, sizeof(buf), &n);
        printf("  toy says:");
        for (int i = 0; i < n; i++) printf(" %02X", buf[i]);
        printf("\n");
        return 0;
    }

    case BLE_GAP_EVENT_CONN_UPDATE:
        log_conn_params(ev->conn_update.conn_handle, "connection updated");
        return 0;

    case BLE_GAP_EVENT_L2CAP_UPDATE_REQ:
    case BLE_GAP_EVENT_CONN_UPDATE_REQ: {
        // The toy asks for other parameters; keep the interval short if it allows that.
        const struct ble_gap_upd_params *peer = ev->conn_update_req.peer_params;
        struct ble_gap_upd_params *self = ev->conn_update_req.self_params;
        ESP_LOGI(TAG, "toy asks for interval %.2f-%.2f ms, latency %d",
                 peer->itvl_min * 1.25, peer->itvl_max * 1.25, peer->latency);
        if (self) {
            *self = *peer;
            if (self->itvl_min < conn_params.itvl_min) self->itvl_min = conn_params.itvl_min;
            if (self->itvl_max > conn_params.itvl_max && self->itvl_min <= conn_params.itvl_max) {
                self->itvl_max = conn_params.itvl_max;
            }
            self->latency = 0;
        }
        return 0;
    }

    case BLE_GAP_EVENT_DISC_COMPLETE:
        if (!connecting && conn == BLE_HS_CONN_HANDLE_NONE) start_scan();
        return 0;

    default:
        return 0;
    }
}

static void start_scan(void)
{
    struct ble_gap_disc_params p = {
        .passive = 0,               // active: the name may be in the scan response
        .filter_duplicates = 0,     // repeated reports keep the meter live
    };
    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "looking for \"%s...\" - switch the toy on (close the phone app)", name_prefix);
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "scan failed to start: %d", rc);
    }
}

// Cancels whatever is stuck (connect attempt, scan, half-finished setup) and rescans.
static void recover_link(void)
{
    if (conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);   // disconnect handler rescans
        return;
    }
    ble_gap_conn_cancel();
    ble_gap_disc_cancel();
    connecting = false;
    start_scan();
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &own_addr_type);
    start_scan();
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "BLE host reset, reason %d", reason);
}

static void host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// ------------------------------------------------------------------ control task
// Sends neutral when a timed command runs out, and restarts the scan when the
// link has been down (or stuck in setup) for too long.
static void control_task(void *param)
{
    TickType_t down_since = 0;
    for (;;) {
        TickType_t now = xTaskGetTickCount();

        TickType_t rel = release_at;
        if (rel && (int32_t)(now - rel) >= 0) {
            send_frame(0x01, 0x00, 0x00, 0, true, false);
        }

        if (ready || meter) {
            down_since = 0;
        } else if (!down_since) {
            down_since = now ? now : 1;
        } else if (now - down_since > pdMS_TO_TICKS(LINK_RECOVER_MS) &&
                   now - link_progress > pdMS_TO_TICKS(LINK_RECOVER_MS)) {
            ESP_LOGW(TAG, "no working link for %d s - restarting the scan", LINK_RECOVER_MS / 1000);
            down_since = now ? now : 1;
            recover_link();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ------------------------------------------------------------------ console
static void print_help(void)
{
    printf("\nCommands (type, then Enter):\n"
           "  fwd back left right [ms]   drive (default 500 ms; 0 = until n)\n"
           "  bedup beddown [ms]         truck bed (default 1000 ms)\n"
           "  demo                       truck demo routine\n"
           "  dig [ms]                   excavator bucket (default 1000 ms)\n"
           "  rotleft rotright [ms]      excavator rotate (default 500 ms)\n"
           "  n                          neutral (stop)\n"
           "  frame a b c                send payload bytes a b c (hex)\n"
           "  wnr                        toggle write-without-response (test)\n"
           "  meter                      signal strength of nearby toys (no connection); again = connect\n"
           "  target <prefix>            connect to toys whose name starts with this (default GP7WCAR)\n"
           "  dc                         disconnect (then reconnects)\n"
           "  reset                      restart the ESP32\n"
           "  help                       this list\n\n");
}

static void handle_line(char *line)
{
    while (*line == ' ') line++;
    if (!*line) return;
    printf("> %s\n", line);

    char word[16];
    int ms = -1;
    if (sscanf(line, "%15s %d", word, &ms) < 1) return;

    for (int i = 0; i < NCONTROLS; i++) {
        if (!strcmp(word, controls[i].name)) {
            const ctrl_t *c = &controls[i];
            send_ctrl(c->b6, c->b7, c->b8, ms >= 0 ? ms : c->default_ms, true);
            return;
        }
    }

    if (!strcmp(word, "n") || !strcmp(word, "stop")) {
        send_neutral(true);
    } else if (!strcmp(word, "frame")) {
        unsigned a, b, c;
        if (sscanf(line + 5, "%x %x %x", &a, &b, &c) != 3 || a > 0xFF || b > 0xFF || c > 0xFF) {
            printf("  usage: frame <b6> <b7> <b8> (hex)   e.g. frame 01 01 01\n");
            return;
        }
        send_ctrl((uint8_t)a, (uint8_t)b, (uint8_t)c, 0, true);
    } else if (!strcmp(word, "wnr")) {
        no_rsp = !no_rsp;
        printf("  write-without-response %s\n", no_rsp ? "ON" : "OFF");
    } else if (!strcmp(word, "meter")) {
        meter = !meter;
        if (meter) {
            printf("  signal meter ON (no connection). Type meter again to connect.\n");
            if (conn != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
            } else {
                ble_gap_conn_cancel();
                connecting = false;
                start_scan();
            }
        } else {
            printf("  signal meter OFF: connecting\n");
            start_scan();
        }
    } else if (!strcmp(word, "target")) {
        char p[sizeof(name_prefix)];
        if (sscanf(line + 6, "%23s", p) != 1) {
            printf("  usage: target <name prefix>   e.g. target GP7WCAR_1305AA972E08\n");
            return;
        }
        strcpy(name_prefix, p);
        printf("  now looking for \"%s...\"\n", name_prefix);
        if (conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    } else if (!strcmp(word, "dc")) {
        if (conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    } else if (!strcmp(word, "reset")) {
        printf("  restarting...\n");
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    } else if (!strcmp(word, "help") || !strcmp(word, "?")) {
        print_help();
    } else {
        printf("  unknown command - type help\n");
    }
}

static void console_task(void *param)
{
    char line[96];
    int len = 0;
    for (;;) {
        uint8_t ch;
        if (usb_serial_jtag_read_bytes(&ch, 1, portMAX_DELAY) <= 0) continue;
        if (ch == '\r' || ch == '\n') {
            line[len] = 0;
            handle_line(line);
            len = 0;
        } else if (ch == 0x08 || ch == 0x7F) {
            if (len) len--;
        } else if (len < (int)sizeof(line) - 1 && ch >= 0x20) {
            line[len++] = (char)ch;
        }
    }
}

// ------------------------------------------------------------------ main
void app_main(void)
{
    // Console input needs the USB-Serial-JTAG driver; route printf through it too.
    usb_serial_jtag_driver_config_t ucfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&ucfg));
    usb_serial_jtag_vfs_use_driver();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    xTaskCreate(console_task, "console", 4096, NULL, 5, NULL);
    xTaskCreate(control_task, "control", 3072, NULL, 5, NULL);
    nimble_port_freertos_init(host_task);
}
