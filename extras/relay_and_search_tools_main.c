// BLE relay / logger for the "GP7WCAR" toy car (HiGoGo app).
//
// The ESP32 sits between the phone app and the car:
//
//     HiGoGo app  <--BLE-->  ESP32  <--BLE-->  car
//
// 1. It scans for the car (name starts with GP7WCAR), copies its advertising data,
//    connects to it and uses service 0xFFF0:
//       0xFFF2  Write          commands to the car
//       0xFFF1  Notify, Read   messages from the car
// 2. Once connected, it advertises itself with the car's exact advertising data and
//    offers the same FFF0/FFF1/FFF2 service. The app connects to the ESP32 instead.
// 3. Everything is forwarded both ways and printed:
//       APP->CAR   bytes the app wrote to FFF2  ('*' = byte changed since the previous one)
//       CAR->APP   notifications from FFF1
//    Identical repeats are counted instead of printed.
//
// You can also type into the serial monitor (then Enter):
//   01 02         send bytes to the car's FFF2 (hex; "0102" and "0x01,0x02" work too)
//   rep 100 01    send the bytes every 100 ms until "stop"
//   stop          stop repeating
//   r             read the car's FFF1
//   dc            disconnect from the car (it then rescans and reconnects)
//   help          this list

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdbool.h>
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
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static char name_prefix[24] = "GP7WCAR";   // change at run time with "target <prefix>"
#define MAX_CMD         64
#define MAX_PDU         256
#define MIN_REPEAT_MS   20
#define ADV_MAX         31

static const char *TAG = "car";

static const ble_uuid16_t SVC_UUID    = BLE_UUID16_INIT(0xFFF0);
static const ble_uuid16_t NOTIFY_UUID = BLE_UUID16_INIT(0xFFF1);
static const ble_uuid16_t WRITE_UUID  = BLE_UUID16_INIT(0xFFF2);
#define CCCD_UUID16     0x2902

static uint8_t own_addr_type;

// ---- car side (we are the central)
static volatile uint16_t conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t svc_start, svc_end, h_notify, h_write, h_cccd;
static uint8_t write_props;
static volatile bool ready;
static volatile bool connecting;

static volatile TickType_t link_progress;   // last step of connection setup (watchdog)
static volatile bool meter;            // "meter": print RSSI live, don't connect
static bool have_target;
static ble_addr_t target;
static char car_name[32];
static uint8_t adv_raw[ADV_MAX], rsp_raw[ADV_MAX];
static uint8_t adv_len, rsp_len;
static int adv_seen;

static uint8_t car_val[MAX_PDU];        // last FFF1 value from the car (served to app reads)
static uint16_t car_val_len;

// ---- app side (we are the peripheral)
static volatile uint16_t app_conn = BLE_HS_CONN_HANDLE_NONE;
static volatile bool app_subscribed;
static uint16_t srv_fff1_handle;

// ---- repeat state, shared between the console task and the repeat task
static portMUX_TYPE rep_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t rep_data[MAX_CMD];
static int rep_len;
static volatile int rep_ms;

// ---- car protocol (decoded from the HiGoGo app, tested from the ESP32):
//   5A 6B 02 00 04 | 02 b6 b7 b8 | sum of all previous bytes (low 8 bits)
//   neutral    01 00 00
//   forward    01 01 01      reverse  01 02 02      left  01 04 03      right  01 08 04
//   left (2)   02 08 00      demo     04 10 00      bed down 08 20 00   bed up 10 40 00
// The app sends on press and sends neutral on release.
static volatile TickType_t release_at;  // when to send neutral after a timed command (0 = never)

typedef struct {
    const char *name;
    uint8_t b6, b7, b8;
    int default_ms;         // how long before neutral is sent (0 = stays until "n")
} ctrl_t;

static const ctrl_t controls[] = {
    { "fwd",     0x01, 0x01, 0x01, 500 },
    { "back",    0x01, 0x02, 0x02, 500 },
    { "reverse", 0x01, 0x02, 0x02, 500 },
    { "rev",     0x01, 0x02, 0x02, 500 },
    { "left",    0x01, 0x04, 0x03, 500 },
    { "right",   0x01, 0x08, 0x04, 500 },
    { "left2",   0x02, 0x08, 0x00, 500 },
    { "demo",    0x04, 0x10, 0x00, 300 },
    { "beddown", 0x08, 0x20, 0x00, 1000 },
    { "bedup",   0x10, 0x40, 0x00, 1000 },
    // Excavator (same protocol; found by trying frames)
    // Drive group (b6 = 01): each bit of b7 is one function, b8 is ignored.
    // Bits 20 and 80 do nothing; there is no "empty bucket" over BLE.
    { "dig",       0x01, 0x10, 0x05, 1000 },    // bucket, digging motion
    { "rotleft",   0x08, 0x20, 0x00, 500 },     // (truck: bed down)
    { "rotright",  0x10, 0x40, 0x00, 500 },     // (truck: bed up)
    { "rotright2", 0x01, 0x40, 0x07, 500 },     // same as rotright, via the drive group
};
#define NCONTROLS (int)(sizeof(controls) / sizeof(controls[0]))

// Candidates for "sound off" / other hidden commands, stepped through with "t".
// Bytes after 5A 6B, without checksum. Each is followed by neutral after 400 ms.
static const struct { uint8_t len; uint8_t b[8]; const char *why; } cands[] = {
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x20, 0x80, 0x00 }, "next free bit in b6 (20)" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x40, 0x00, 0x00 }, "b6 = 40" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x80, 0x00, 0x00 }, "b6 = 80" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x10, 0x05 }, "drive group, button 5" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x20, 0x06 }, "drive group, button 6" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x40, 0x07 }, "drive group, button 7" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x80, 0x08 }, "drive group, button 8" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x00, 0x00, 0x00 }, "all zero payload" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x00, 0x05 }, "b8 = 5 alone" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x00, 0x10 }, "b8 = 10" },
    { 7, { 0x02, 0x00, 0x04, 0x02, 0x01, 0x00, 0x80 }, "b8 = 80" },
    { 7, { 0x02, 0x00, 0x04, 0x01, 0x01, 0x00, 0x00 }, "payload type 01" },
    { 7, { 0x02, 0x00, 0x04, 0x03, 0x01, 0x00, 0x00 }, "payload type 03" },
    { 7, { 0x02, 0x00, 0x04, 0x04, 0x01, 0x00, 0x00 }, "payload type 04" },
    { 7, { 0x01, 0x00, 0x04, 0x02, 0x01, 0x00, 0x00 }, "message type 01" },
    { 7, { 0x03, 0x00, 0x04, 0x02, 0x01, 0x00, 0x00 }, "message type 03" },
    { 7, { 0x04, 0x00, 0x04, 0x02, 0x01, 0x00, 0x00 }, "message type 04" },
    { 6, { 0x01, 0x00, 0x03, 0x01, 0x00, 0x00 },       "message type 01, short" },
    { 4, { 0x01, 0x00, 0x01, 0x00 },                   "message type 01, 1-byte payload 00" },
    { 4, { 0x01, 0x00, 0x01, 0x01 },                   "message type 01, 1-byte payload 01" },
    { 4, { 0x03, 0x00, 0x01, 0x00 },                   "message type 03, 1-byte payload 00" },
    { 4, { 0x03, 0x00, 0x01, 0x01 },                   "message type 03, 1-byte payload 01" },
};
#define NCANDS (int)(sizeof(cands) / sizeof(cands[0]))
static int next_cand;

static void start_scan(void);
static void advertise(void);
static bool car_write(const uint8_t *d, int n);
static bool car_write_wait(const uint8_t *d, int n, int timeout_ms);

// Sweep: runs one byte through 00..FF (see sweep_body), neutral after each step.
static volatile char sweep_kind;        // 0 = off, else 'a'..'e'
static volatile int sweep_val;
#define SWEEP_STEP_MS   150             // candidate, wait, neutral, wait

static bool sweep_body(char kind, uint8_t v, uint8_t *b)
{
    const uint8_t base[7] = { 0x02, 0x00, 0x04, 0x02, 0x01, 0x00, 0x00 };
    memcpy(b, base, sizeof(base));
    switch (kind) {
    case 'a': b[0] = v; break;                          // message type   (02 in the app)
    case 'b': b[1] = v; break;                          // byte after it  (00 in the app)
    case 'c': b[3] = v; break;                          // payload type   (02 in the app)
    case 'd': b[4] = v; b[5] = (uint8_t)(v * 4); break; // special-function byte b6, b7 = b6*4
    case 'e': b[6] = v; break;                          // b8
    case 'f': b[5] = v; break;                          // b7 (with b6 = 01, the drive group)
    default: return false;
    }
    return true;
}

static bool send_pkt_q(const uint8_t *body, int len, int hold_ms, bool print);

// Sends 5A 6B <body> <checksum>; hold_ms > 0 sends neutral that much later.
static void send_pkt(const uint8_t *body, int len, int hold_ms)
{
    send_pkt_q(body, len, hold_ms, true);
}

static bool send_pkt_q(const uint8_t *body, int len, int hold_ms, bool print)
{
    uint8_t f[MAX_CMD];
    if (len + 3 > (int)sizeof(f)) return false;
    f[0] = 0x5A;
    f[1] = 0x6B;
    memcpy(f + 2, body, (size_t)len);
    int n = len + 2;
    uint8_t sum = 0;
    for (int i = 0; i < n; i++) sum += f[i];
    f[n++] = sum;
    if (!car_write_wait(f, n, 2000)) {
        if (!ready) printf("  car not connected\n");
        return false;
    }
    if (!print) return true;
    printf("ESP->CAR");
    for (int i = 0; i < n; i++) printf(" %02X", f[i]);
    if (hold_ms > 0) {
        printf("   (neutral in %d ms)", hold_ms);
        TickType_t t = xTaskGetTickCount() + pdMS_TO_TICKS(hold_ms);
        release_at = t ? t : 1;
    } else {
        release_at = 0;
    }
    printf("\n");
    return true;
}

static void send_ctrl(uint8_t b6, uint8_t b7, uint8_t b8, int hold_ms)
{
    const uint8_t body[] = { 0x02, 0x00, 0x04, 0x02, b6, b7, b8 };
    send_pkt(body, sizeof(body), hold_ms);
}
static int gap_event(struct ble_gap_event *ev, void *arg);

// ------------------------------------------------------------------ logging
static uint32_t now_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

static void print_hex(const char *prefix, const uint8_t *d, int n)
{
    printf("%s", prefix);
    for (int i = 0; i < n; i++) {
        printf(" %02X", d[i]);
    }
    printf("   (%d byte%s)\n", n, n == 1 ? "" : "s");
}

// Prints a message unless it equals the previous one of the same direction;
// marks changed bytes with '*' and reports how often the previous one repeated.
typedef struct {
    const char *label;
    uint8_t last[MAX_PDU];
    int last_len;
    uint32_t same;
} msglog_t;

static msglog_t log_app = { .label = "APP->CAR", .last_len = -1 };
static msglog_t log_car = { .label = "CAR->APP", .last_len = -1 };

static void log_msg(msglog_t *l, const uint8_t *d, int n)
{
    if (n == l->last_len && memcmp(d, l->last, (size_t)n) == 0) {
        l->same++;
        return;
    }
    if (l->same) {
        printf("                    (%s: previous one repeated %lu more times)\n", l->label, (unsigned long)l->same);
    }
    printf("%8lu ms  %s ", (unsigned long)now_ms(), l->label);
    for (int i = 0; i < n; i++) {
        bool changed = n == l->last_len && d[i] != l->last[i];
        printf("%02X%c", d[i], changed ? '*' : ' ');
    }
    printf("  (%d)\n", n);
    memcpy(l->last, d, (size_t)n);
    l->last_len = n;
    l->same = 0;
}

static void print_help(void)
{
    printf("\nOpen the HiGoGo app and connect to the car: it now connects through the ESP32.\n"
           "Commands (type, then Enter):\n"
           "  fwd back left right left2 [ms]   drive for ms (default 500; 0 = until \"n\")\n"
           "                                   (reverse / rev = back)\n"
           "  bedup beddown [ms]               move the bed (default 1000 ms)\n"
           "  demo                             demo routine\n"
           "  excavator: dig [ms] (1000), rotleft rotright [ms] (500)\n"
           "  n             neutral (stop)\n"
           "  t             try the next sound-off candidate (t0 = start over, t5 = jump to 5)\n"
           "  sweep a..f [start]   run one frame byte through 00..FF, n = stop\n"
           "                a msg type, b byte 3, c payload type, d b6 (b7=b6*4), e b8, f b7\n"
           "  frame a b c   send 5A 6B 02 00 04 02 a b c + checksum\n"
           "  pkt ...       send 5A 6B <bytes> + checksum\n"
           "  0x01 0x02     send raw bytes to the car's FFF2 (hex)\n"
           "  rep 100 01    send the bytes every 100 ms until \"stop\"\n"
           "  stop          stop repeating\n"
           "  r             read the car's FFF1\n"
           "  dc            disconnect from the car (then rescans)\n"
           "  target GP7W   connect to devices whose name starts with this (default GP7WCAR)\n"
           "  meter         live signal strength of nearby toys (no connection); again = connect\n"
           "  reset         restart the ESP32\n"
           "  help          this list\n\n");
}

// ------------------------------------------------------------------ car: GATT client
// Writes to the car that still wait for the car's acknowledgement.
static int writes_pending;

static int on_write(uint16_t c, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    if (__atomic_load_n(&writes_pending, __ATOMIC_SEQ_CST) > 0) {
        __atomic_sub_fetch(&writes_pending, 1, __ATOMIC_SEQ_CST);
    }
    if (err->status != 0) {
        printf("  write to car failed: status %d\n", err->status);
    }
    return 0;
}

// Queues one write; returns 0, a NimBLE error, or -1 when not connected.
static int car_write_rc(const uint8_t *d, int n)
{
    if (!ready || conn == BLE_HS_CONN_HANDLE_NONE) {
        return -1;
    }
    if (write_props & BLE_GATT_CHR_PROP_WRITE_NO_RSP) {
        return ble_gattc_write_no_rsp_flat(conn, h_write, d, (uint16_t)n);
    }
    int rc = ble_gattc_write_flat(conn, h_write, d, (uint16_t)n, on_write, NULL);
    if (rc == 0) {
        __atomic_add_fetch(&writes_pending, 1, __ATOMIC_SEQ_CST);
    }
    return rc;
}

// Non-blocking (used from the BLE host task for the relay).
static bool car_write(const uint8_t *d, int n)
{
    int rc = car_write_rc(d, n);
    if (rc > 0) {
        printf("  write to car not queued: %d\n", rc);
    }
    return rc == 0;
}

// Blocking (console / repeat tasks only): waits until the car has acknowledged
// the previous write, so writes are never dropped because the queue is full.
static bool car_write_wait(const uint8_t *d, int n, int timeout_ms)
{
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    int rc = -1;
    while ((int32_t)(xTaskGetTickCount() - end) < 0) {
        if (!ready) {
            return false;
        }
        if (__atomic_load_n(&writes_pending, __ATOMIC_SEQ_CST) == 0) {
            rc = car_write_rc(d, n);
            if (rc == 0) {
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    printf("  car did not accept the write in %d ms (rc %d, %d pending)\n", timeout_ms, rc,
           __atomic_load_n(&writes_pending, __ATOMIC_SEQ_CST));
    return false;
}

static int on_read(uint16_t c, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    if (err->status == 0 && attr) {
        uint16_t n = 0;
        ble_hs_mbuf_to_flat(attr->om, car_val, sizeof(car_val), &n);
        car_val_len = n;
        print_hex("car FFF1 read:", car_val, n);
    } else if (err->status != BLE_HS_EDONE) {
        printf("  read failed: status %d\n", err->status);
    }
    return 0;
}

static void set_ready(void)
{
    ready = true;
    ESP_LOGI(TAG, "car READY");
    if (h_notify) {
        ble_gattc_read(conn, h_notify, on_read, NULL);
    }
    print_help();
    advertise();
}

static int on_subscribed(uint16_t c, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    if (err->status == 0) {
        ESP_LOGI(TAG, "notifications from car FFF1 enabled");
    } else {
        ESP_LOGW(TAG, "enabling notifications failed: status %d", err->status);
    }
    set_ready();
    return 0;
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
    if (h_cccd) {
        static const uint8_t enable[2] = { 0x01, 0x00 };
        ble_gattc_write_flat(c, h_cccd, enable, sizeof(enable), on_subscribed, NULL);
    } else {
        ESP_LOGW(TAG, "FFF1 has no notification descriptor; continuing without notifications");
        set_ready();
    }
    return 0;
}

static int on_chr(uint16_t c, const struct ble_gatt_error *err, const struct ble_gatt_chr *chr, void *arg)
{
    if (err->status == 0) {
        char u[BLE_UUID_STR_LEN];
        printf("  characteristic %s  handle %u  properties 0x%02X\n",
               ble_uuid_to_str(&chr->uuid.u, u), chr->val_handle, chr->properties);
        if (ble_uuid_cmp(&chr->uuid.u, &NOTIFY_UUID.u) == 0) h_notify = chr->val_handle;
        if (ble_uuid_cmp(&chr->uuid.u, &WRITE_UUID.u) == 0) {
            h_write = chr->val_handle;
            write_props = chr->properties;
        }
        return 0;
    }
    if (err->status != BLE_HS_EDONE) {
        ESP_LOGE(TAG, "characteristic discovery failed: status %d", err->status);
        ble_gap_terminate(c, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    if (!h_write) {
        ESP_LOGE(TAG, "FFF2 not found - is this the right device?");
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
        // The toys' FFF0 service has this exact layout (6 handles):
        //   +0 service, +1 FFF1 declaration, +2 FFF1 value, +3 FFF1 CCCD,
        //   +4 FFF2 declaration, +5 FFF2 value.
        // Use it directly: characteristic discovery stalls on a weak link.
        h_notify = svc_start + 2;
        h_cccd = svc_start + 3;
        h_write = svc_start + 5;
        write_props = BLE_GATT_CHR_PROP_WRITE;
        printf("Service FFF0: handles %u..%u - using the known layout: FFF1 = %u, CCCD = %u, FFF2 = %u\n",
               svc_start, svc_end, h_notify, h_cccd, h_write);
        static const uint8_t enable[2] = { 0x01, 0x00 };
        ble_gattc_write_flat(c, h_cccd, enable, sizeof(enable), on_subscribed, NULL);
        return 0;
    }
    printf("Service FFF0: handles %u..%u, discovering characteristics\n", svc_start, svc_end);
    ble_gattc_disc_all_chrs(c, svc_start, svc_end, on_chr, NULL);
    return 0;
}

static int on_mtu(uint16_t c, const struct ble_gatt_error *err, uint16_t mtu, void *arg)
{
    link_progress = xTaskGetTickCount();
    if (err->status == 0) {
        printf("MTU %u, discovering services\n", mtu);
    } else {
        printf("MTU exchange failed (status %d), discovering services anyway\n", err->status);
    }
    ble_gattc_disc_svc_by_uuid(c, &SVC_UUID.u, on_svc, NULL);
    return 0;
}

static void reset_car_state(void)
{
    conn = BLE_HS_CONN_HANDLE_NONE;
    ready = false;
    svc_start = svc_end = h_notify = h_write = h_cccd = 0;
    write_props = 0;
    __atomic_store_n(&writes_pending, 0, __ATOMIC_SEQ_CST);
}

// ------------------------------------------------------------------ car: GAP (central)
static void connect_target(void)
{
    print_hex("car advertising data:", adv_raw, adv_len);
    if (rsp_len) print_hex("car scan response:   ", rsp_raw, rsp_len);
    connecting = true;
    ble_gap_disc_cancel();
    int rc = ble_gap_connect(own_addr_type, &target, 10000, NULL, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "connect failed to start: %d", rc);
        connecting = false;
        have_target = false;
        start_scan();
    }
}

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_DISC: {
        if (connecting || conn != BLE_HS_CONN_HANDLE_NONE) return 0;
        const struct ble_gap_disc_desc *d = &ev->disc;
        if (d->length_data > ADV_MAX) return 0;
        if (meter) {
            static TickType_t last;
            struct ble_hs_adv_fields f;
            if (ble_hs_adv_parse_fields(&f, d->data, d->length_data) != 0 || !f.name ||
                f.name_len < strlen(name_prefix) || memcmp(f.name, name_prefix, strlen(name_prefix)) != 0) {
                return 0;
            }
            TickType_t now = xTaskGetTickCount();
            if (now - last >= pdMS_TO_TICKS(250)) {
                last = now;
                int bars = (d->rssi + 100) / 5;             // -100 dBm = 0 ... -40 dBm = 12
                if (bars < 0) bars = 0;
                if (bars > 14) bars = 14;
                printf("meter  %.*s  %4d dBm  %.*s\n", f.name_len, (const char *)f.name, d->rssi,
                       bars, "##############");
            }
            return 0;
        }
        if (!have_target) {
            struct ble_hs_adv_fields f;
            if (ble_hs_adv_parse_fields(&f, d->data, d->length_data) != 0) return 0;
            if (!f.name || f.name_len < strlen(name_prefix) ||
                memcmp(f.name, name_prefix, strlen(name_prefix)) != 0) {
                return 0;
            }
            int nl = f.name_len < sizeof(car_name) - 1 ? f.name_len : sizeof(car_name) - 1;
            memcpy(car_name, f.name, (size_t)nl);
            car_name[nl] = 0;
            target = d->addr;
            have_target = true;
            adv_len = rsp_len = 0;
            adv_seen = 0;
            const uint8_t *a = d->addr.val;
            ESP_LOGI(TAG, "found %s  %02X:%02X:%02X:%02X:%02X:%02X  RSSI %d dBm",
                     car_name, a[5], a[4], a[3], a[2], a[1], a[0], d->rssi);
        } else if (ble_addr_cmp(&d->addr, &target) != 0) {
            return 0;
        }
        if (d->event_type == BLE_HCI_ADV_RPT_EVTYPE_SCAN_RSP) {
            memcpy(rsp_raw, d->data, d->length_data);
            rsp_len = d->length_data;
        } else {
            memcpy(adv_raw, d->data, d->length_data);
            adv_len = d->length_data;
            adv_seen++;
        }
        // Connect once we have the advertising data and the scan response
        // (or it is clear there is no scan response).
        if (adv_len && (rsp_len || adv_seen >= 5)) {
            connect_target();
        }
        return 0;
    }

    case BLE_GAP_EVENT_CONNECT:
        connecting = false;
        if (ev->connect.status != 0) {
            ESP_LOGW(TAG, "connection to car failed (status %d), scanning again", ev->connect.status);
            have_target = false;
            start_scan();
            return 0;
        }
        reset_car_state();
        conn = ev->connect.conn_handle;
        link_progress = xTaskGetTickCount();
        ESP_LOGI(TAG, "connected to car, exchanging MTU");
        // One request at a time: some toys ignore a request sent while another is pending.
        if (ble_gattc_exchange_mtu(conn, on_mtu, NULL) != 0) {
            ble_gattc_disc_svc_by_uuid(conn, &SVC_UUID.u, on_svc, NULL);
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "car disconnected (reason 0x%03X), scanning again", ev->disconnect.reason);
        rep_ms = 0;
        reset_car_state();
        have_target = false;
        ble_gap_adv_stop();
        start_scan();
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        uint8_t buf[MAX_PDU];
        uint16_t n = 0;
        ble_hs_mbuf_to_flat(ev->notify_rx.om, buf, sizeof(buf), &n);
        if (ev->notify_rx.attr_handle != h_notify) {
            print_hex("car notify (other handle):", buf, n);
            return 0;
        }
        memcpy(car_val, buf, n);
        car_val_len = n;
        log_msg(&log_car, buf, n);
        if (app_conn != BLE_HS_CONN_HANDLE_NONE && app_subscribed) {
            struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, n);
            if (om) ble_gatts_notify_custom(app_conn, srv_fff1_handle, om);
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
        .passive = 0,               // active: also get the scan response
        .filter_duplicates = 0,     // need repeated reports to collect adv + scan response
    };
    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "scanning for \"%s...\" - switch the toy on (and disconnect LightBlue / the app)", name_prefix);
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "scan failed to start: %d", rc);
    }
}

// ------------------------------------------------------------------ app: GATT server
static int srv_access(uint16_t c, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t buf[MAX_PDU];
        uint16_t n = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &n) != 0) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        log_msg(&log_app, buf, n);
        if (!car_write(buf, n)) {
            printf("  (not forwarded: car not connected)\n");
        }
        return 0;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        print_hex("app read FFF1, answered:", car_val, car_val_len);
        return os_mbuf_append(ctxt->om, car_val, car_val_len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &SVC_UUID.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &NOTIFY_UUID.u,
                .access_cb = srv_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &srv_fff1_handle,
            },
            {
                .uuid = &WRITE_UUID.u,
                .access_cb = srv_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            { 0 },
        },
    },
    { 0 },
};

// ------------------------------------------------------------------ app: GAP (peripheral)
static int app_event(struct ble_gap_event *ev, void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status == 0) {
            app_conn = ev->connect.conn_handle;
            ESP_LOGI(TAG, "APP connected to the ESP32");
        } else {
            advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "APP disconnected (reason 0x%03X)", ev->disconnect.reason);
        app_conn = BLE_HS_CONN_HANDLE_NONE;
        app_subscribed = false;
        advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle == srv_fff1_handle) {
            app_subscribed = ev->subscribe.cur_notify;
            ESP_LOGI(TAG, "APP %s FFF1 notifications", app_subscribed ? "subscribed to" : "unsubscribed from");
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU %u on connection %u", ev->mtu.value, ev->mtu.conn_handle);
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        return 0;

    default:
        return 0;
    }
}

static void advertise(void)
{
    if (!ready || app_conn != BLE_HS_CONN_HANDLE_NONE || ble_gap_adv_active()) {
        return;
    }
    ble_svc_gap_device_name_set(car_name);
    int rc = ble_gap_adv_set_data(adv_raw, adv_len);
    if (rc == 0 && rsp_len) {
        rc = ble_gap_adv_rsp_set_data(rsp_raw, rsp_len);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "could not set advertising data: %d", rc);
        return;
    }
    struct ble_gap_adv_params p = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &p, app_event, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "advertising as %s - connect with the HiGoGo app now", car_name);
    } else {
        ESP_LOGE(TAG, "advertising failed to start: %d", rc);
    }
}

// ------------------------------------------------------------------ host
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

// ------------------------------------------------------------------ console
// Called when there has been no working link to the toy for a while: cancel
// whatever is stuck (connect attempt, scan, half-finished discovery) and rescan.
static void recover_link(void)
{
    if (conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);   // disconnect handler rescans
        return;
    }
    ble_gap_conn_cancel();
    ble_gap_disc_cancel();
    connecting = false;
    have_target = false;
    start_scan();
}

#define LINK_RECOVER_MS 30000

static void repeat_task(void *param)
{
    TickType_t down_since = 0;
    uint8_t d[MAX_CMD];
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (ready || meter) {
            down_since = 0;
        } else if (!down_since) {
            down_since = now ? now : 1;
        } else if (now - down_since > pdMS_TO_TICKS(LINK_RECOVER_MS) &&
                   now - link_progress > pdMS_TO_TICKS(LINK_RECOVER_MS)) {
            printf("No working link to the toy for %d s - restarting the scan "
                   "(type \"reset\" to restart the board)\n", LINK_RECOVER_MS / 1000);
            down_since = now ? now : 1;
            recover_link();
        }
        TickType_t rel = release_at;
        if (rel && (int32_t)(xTaskGetTickCount() - rel) >= 0) {
            send_ctrl(0x01, 0x00, 0x00, 0);       // neutral
        }
        char kind = sweep_kind;
        if (kind) {
            if (!ready) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            int v = sweep_val;
            if (v > 0xFF) {
                printf("sweep %c done\n", kind);
                sweep_kind = 0;
                continue;
            }
            uint8_t body[7];
            static const uint8_t neutral[7] = { 0x02, 0x00, 0x04, 0x02, 0x01, 0x00, 0x00 };
            sweep_body(kind, (uint8_t)v, body);
            uint8_t sum = 0x5A + 0x6B;
            for (int i = 0; i < 7; i++) sum += body[i];
            if (!send_pkt_q(body, 7, 0, false)) {
                vTaskDelay(pdMS_TO_TICKS(200));         // retry the same value
                continue;
            }
            printf("sweep %c %02X:  5A 6B %02X %02X %02X %02X %02X %02X %02X %02X\n", kind, v,
                   body[0], body[1], body[2], body[3], body[4], body[5], body[6], sum);
            vTaskDelay(pdMS_TO_TICKS(SWEEP_STEP_MS));
            while (ready && !send_pkt_q(neutral, 7, 0, false)) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            vTaskDelay(pdMS_TO_TICKS(SWEEP_STEP_MS));
            sweep_val = v + 1;
            continue;
        }
        int ms = rep_ms;
        if (ms <= 0 || !ready) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        taskENTER_CRITICAL(&rep_lock);
        int n = rep_len;
        memcpy(d, rep_data, (size_t)n);
        taskEXIT_CRITICAL(&rep_lock);
        car_write_wait(d, n, 1000);
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

// Hex tokens separated by spaces or commas, each optionally prefixed "0x".
// An odd-length token gets a leading 0 ("1" -> 01). Returns byte count or -1.
static int parse_hex(const char *s, uint8_t *out, int max)
{
    int n = 0;
    while (*s) {
        while (*s == ' ' || *s == ',' || *s == '\t') s++;
        if (!*s) break;
        if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
        const char *t = s;
        while (*s && *s != ' ' && *s != ',' && *s != '\t') {
            if (!isxdigit((unsigned char)*s)) return -1;
            s++;
        }
        int len = (int)(s - t);
        if (len == 0) return -1;
        int odd = len & 1;
        for (int i = 0; i < len; ) {
            char hx[3] = { 0 };
            if (odd) {
                hx[0] = t[i++];
                odd = 0;
            } else {
                hx[0] = t[i++];
                hx[1] = t[i++];
            }
            if (n >= max) return -1;
            out[n++] = (uint8_t)strtoul(hx, NULL, 16);
        }
    }
    return n;
}

static void handle_line(char *line)
{
    while (*line == ' ') line++;
    if (!*line) return;
    printf("> %s\n", line);

    // Named controls: "<name> [ms]".
    char word[16];
    int ms = -1;
    if (sscanf(line, "%15s %d", word, &ms) >= 1) {
        for (int i = 0; i < NCONTROLS; i++) {
            if (!strcmp(word, controls[i].name)) {
                const ctrl_t *c = &controls[i];
                send_ctrl(c->b6, c->b7, c->b8, ms >= 0 ? ms : c->default_ms);
                return;
            }
        }
    }

    if (!strcmp(line, "help") || !strcmp(line, "?")) {
        print_help();
    } else if (!strcmp(line, "n") || !strcmp(line, "neutral")) {
        if (sweep_kind) printf("  sweep %c stopped at %02X\n", sweep_kind, sweep_val);
        sweep_kind = 0;
        send_ctrl(0x01, 0x00, 0x00, 0);
    } else if (!strncmp(line, "sweep ", 6)) {
        char k = 0;
        unsigned start = 0;
        uint8_t tmp[7];
        if (sscanf(line + 6, " %c %x", &k, &start) < 1 || !sweep_body(k, 0, tmp) || start > 0xFF) {
            printf("  usage: sweep <a-f> [start hex]   e.g. sweep a   or   sweep c 40\n");
            return;
        }
        sweep_val = (int)start;
        sweep_kind = k;
        printf("  sweep %c from %02X - type n to stop\n", k, start);
    } else if (!strcmp(line, "t")) {
        if (next_cand >= NCANDS) {
            printf("  all %d candidates tried - type t0 to start over\n", NCANDS);
            return;
        }
        printf("  candidate %d/%d: %s\n", next_cand + 1, NCANDS, cands[next_cand].why);
        send_pkt(cands[next_cand].b, cands[next_cand].len, 400);
        next_cand++;
    } else if (!strncmp(line, "t", 1) && isdigit((unsigned char)line[1])) {
        int k = atoi(line + 1);
        if (k < 0 || k > NCANDS) {
            printf("  t0..t%d\n", NCANDS);
            return;
        }
        next_cand = k ? k - 1 : 0;
        printf("  next \"t\" sends candidate %d\n", next_cand + 1);
    } else if (!strncmp(line, "pkt ", 4)) {
        uint8_t d[MAX_CMD];
        int n = parse_hex(line + 4, d, MAX_CMD - 3);
        if (n <= 0) {
            printf("  usage: pkt <bytes after 5A 6B>   e.g. pkt 02 00 04 02 01 00 00\n");
            return;
        }
        send_pkt(d, n, 0);
    } else if (!strncmp(line, "frame ", 6)) {
        uint8_t d[MAX_CMD];
        if (parse_hex(line + 6, d, MAX_CMD) != 3) {
            printf("  usage: frame <b6> <b7> <b8>   e.g. frame 10 40 00\n");
            return;
        }
        send_ctrl(d[0], d[1], d[2], 0);
    } else if (!strcmp(line, "stop")) {
        if (sweep_kind) printf("  sweep %c stopped at %02X\n", sweep_kind, sweep_val);
        sweep_kind = 0;
        rep_ms = 0;
        printf("  repeat stopped\n");
    } else if (!strcmp(line, "r")) {
        if (ready && h_notify) ble_gattc_read(conn, h_notify, on_read, NULL);
        else printf("  car not connected\n");
    } else if (!strncmp(line, "target ", 7)) {
        char p[sizeof(name_prefix)];
        if (sscanf(line + 7, "%23s", p) != 1) {
            printf("  usage: target <name prefix>   e.g. target GP7W\n");
            return;
        }
        strcpy(name_prefix, p);
        have_target = false;
        printf("  now looking for devices named \"%s...\"\n", name_prefix);
        if (conn != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);   // rescans with the new name
        }
    } else if (!strcmp(line, "meter")) {
        meter = !meter;
        if (meter) {
            printf("  signal meter ON: scanning only, no connection. Aim for -70 dBm or better. "
                   "Type meter again to connect.\n");
            if (conn != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);   // disconnect handler rescans
            } else {
                ble_gap_conn_cancel();
                connecting = false;
                start_scan();
            }
        } else {
            printf("  signal meter OFF: connecting to the first matching device\n");
            have_target = false;
            start_scan();
        }
    } else if (!strcmp(line, "reset")) {
        printf("  restarting the board...\n");
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    } else if (!strcmp(line, "dc")) {
        if (conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    } else if (!strncmp(line, "rep ", 4)) {
        char *end;
        long ms = strtol(line + 4, &end, 10);
        uint8_t d[MAX_CMD];
        int n = parse_hex(end, d, MAX_CMD);
        if (end == line + 4 || ms < MIN_REPEAT_MS || n <= 0) {
            printf("  usage: rep <ms, >= %d> <hex bytes>   e.g. rep 100 01\n", MIN_REPEAT_MS);
            return;
        }
        taskENTER_CRITICAL(&rep_lock);
        memcpy(rep_data, d, (size_t)n);
        rep_len = n;
        taskEXIT_CRITICAL(&rep_lock);
        rep_ms = (int)ms;
        print_hex("ESP->CAR (repeating)", d, n);
    } else {
        uint8_t d[MAX_CMD];
        int n = parse_hex(line, d, MAX_CMD);
        if (n <= 0) {
            printf("  not hex and not a command - type help\n");
            return;
        }
        if (car_write_wait(d, n, 2000)) print_hex("ESP->CAR", d, n);
        else if (!ready) printf("  car not connected\n");
    }
}

static void console_task(void *param)
{
    char line[160];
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

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(gatt_svcs) == 0 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(ble_gatts_add_svcs(gatt_svcs) == 0 ? ESP_OK : ESP_FAIL);

    xTaskCreate(console_task, "console", 4096, NULL, 5, NULL);
    xTaskCreate(repeat_task, "repeat", 3072, NULL, 5, NULL);
    nimble_port_freertos_init(host_task);
}
