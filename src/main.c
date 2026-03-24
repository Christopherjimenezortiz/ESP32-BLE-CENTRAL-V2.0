// ============================================================
// CENTRAL - Fixed Version
// Key changes documented inline with [FIX] tags
// ============================================================

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_random.h"

#include "host/ble_hs.h"
#include "host/ble_gatt.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"

static const char *TAG = "CENTRAL";

#define SERVICE_UUID    0x1234
#define COMMAND_UUID    0x2A00
#define RESPONSE_UUID   0x2A01
#define MAX_SENSORS     6

// [FIX] Supervision timeout raised from 256 (2.56s) to 1000 (10s).
// At 256, early-connected nodes timed out while waiting for the rest
// to connect (which can take 15-30s). Cascade disconnects were the result.
#define CONN_SUPERVISION_TIMEOUT 1000

typedef struct {
    uint16_t conn_handle;
    uint8_t  node_id;
    uint16_t command_handle;
    uint16_t response_handle;
    bool     connected;
    bool     discovered;
    uint8_t  received_answer;
    bool     answer_received;
} sensor_t;

static sensor_t sensors[MAX_SENSORS];
static uint8_t  num1, num2, expected_answer;

// [FIX] Derive connected_count from array state instead of maintaining
// a separate counter. A separate counter drifts when a disconnect fires
// before the slot was fully assigned (e.g. disconnect during GATT discovery),
// because the conn_handle lookup fails and the decrement never happens.
static int connected_count(void)
{
    int n = 0;
    for (int i = 0; i < MAX_SENSORS; i++)
        if (sensors[i].connected) n++;
    return n;
}

static int discovered_count(void)
{
    int n = 0;
    for (int i = 0; i < MAX_SENSORS; i++)
        if (sensors[i].connected && sensors[i].discovered) n++;
    return n;
}

// [FIX] Scan-pending flag replaces immediate restart inside GAP callbacks.
// NimBLE does not tolerate overlapping GAP procedures. Calling ble_gap_disc()
// while a connect or discovery is already in flight produces BLE_ERR_UNK_CONN_ID
// and destabilizes all active connections.
static volatile bool scan_pending = false;

// [FIX] Staging variable: carries the node_id parsed from the advertisement
// name into BLE_GAP_EVENT_CONNECT, so we never use slot-index as a proxy for ID.
static uint8_t pending_node_id = 0;

static void request_scan(void);

// ── GATT callbacks ──────────────────────────────────────────

static int disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_chr *chr, void *arg)
{
    if (error->status == BLE_HS_EDONE) {
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (sensors[i].connected && sensors[i].conn_handle == conn_handle) {
                if (sensors[i].command_handle != 0 && sensors[i].response_handle != 0) {
                    // Subscribe to response notifications
                    uint8_t notify[2] = {0x01, 0x00};
                    ble_gattc_write_flat(conn_handle,
                                        sensors[i].response_handle + 1,
                                        notify, 2, NULL, NULL);
                    sensors[i].discovered = true;
                    ESP_LOGI(TAG, "Node %d ready (conn=%d)", sensors[i].node_id, conn_handle);
                } else {
                    ESP_LOGE(TAG, "Missing handles for conn=%d", conn_handle);
                }
                break;
            }
        }

        // [FIX] Scan is requested HERE — after discovery is complete —
        // not inside BLE_GAP_EVENT_CONNECT. This ensures we never start
        // a scan while a GATT procedure is still pending on the new connection.
        if (connected_count() < MAX_SENSORS) {
            request_scan();
        } else {
            ESP_LOGI(TAG, "All 6 sensors connected and discovered.");
        }
        return 0;
    }

    if (error->status != 0 || chr == NULL) return 0;

    uint16_t uuid = ble_uuid_u16(&chr->uuid.u);
    for (int i = 0; i < MAX_SENSORS; i++) {
        if (sensors[i].connected && sensors[i].conn_handle == conn_handle) {
            if (uuid == COMMAND_UUID)       sensors[i].command_handle  = chr->val_handle;
            else if (uuid == RESPONSE_UUID) sensors[i].response_handle = chr->val_handle;
            break;
        }
    }
    return 0;
}

static int disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_svc *svc, void *arg)
{
    if (error->status == BLE_HS_EDONE) return 0;
    if (error->status != 0 || svc == NULL) return 0;

    if (ble_uuid_u16(&svc->uuid.u) == SERVICE_UUID) {
        ble_gattc_disc_all_chrs(conn_handle,
                                svc->start_handle, svc->end_handle,
                                disc_chr_cb, NULL);
    }
    return 0;
}

// ── GAP event handler ───────────────────────────────────────

static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {

    case BLE_GAP_EVENT_DISC: {
        struct ble_hs_adv_fields fields;
        if (ble_hs_adv_parse_fields(&fields, event->disc.data,
                                    event->disc.length_data) != 0)
            return 0;

        if (!fields.name || strncmp((char *)fields.name, "Sensor_", 7) != 0)
            return 0;

        // [FIX] Parse node_id from advertisement name here, store in staging var.
        // Original code assigned node_id = slot_index + 1 at connect time,
        // which is wrong when slots are freed and reused after disconnects.
        uint8_t node_id = (uint8_t)strtol((char *)fields.name + 7, NULL, 16);

        // Skip if already connected
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (sensors[i].connected && sensors[i].node_id == node_id)
                return 0;
        }

        if (connected_count() < MAX_SENSORS) {
            ESP_LOGI(TAG, "Found Sensor_%02X, connecting...", node_id);
            pending_node_id = node_id;    // carry into CONNECT event
            ble_gap_disc_cancel();

            // [FIX] Explicit connection parameters with raised supervision timeout.
            struct ble_gap_conn_params cp = {0};
            cp.scan_itvl          = 0x0010;
            cp.scan_window        = 0x0010;
            cp.itvl_min           = BLE_GAP_INITIAL_CONN_ITVL_MIN;
            cp.itvl_max           = BLE_GAP_INITIAL_CONN_ITVL_MAX;
            cp.latency            = 0;
            cp.supervision_timeout = CONN_SUPERVISION_TIMEOUT;
            cp.min_ce_len         = 0;
            cp.max_ce_len         = 0;

            ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &event->disc.addr,
                            30000, &cp, gap_event, NULL);
        }
        return 0;
    }

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            uint16_t ch = event->connect.conn_handle;
            ESP_LOGI(TAG, "Connected, handle=%d, node_id=%d", ch, pending_node_id);

            // [FIX] node_id comes from pending_node_id (parsed from adv name),
            // not from the array slot index.
            for (int i = 0; i < MAX_SENSORS; i++) {
                if (!sensors[i].connected) {
                    sensors[i].conn_handle = ch;
                    sensors[i].connected   = true;
                    sensors[i].node_id     = pending_node_id;
                    // count is now derived from array — no manual increment needed
                    ble_gattc_disc_all_svcs(ch, disc_svc_cb, NULL);
                    break;
                }
            }
            // [FIX] Do NOT restart scan here. It will be restarted from
            // disc_chr_cb once GATT discovery for this connection finishes.
        } else {
            ESP_LOGE(TAG, "Connect failed, status=%d", event->connect.status);
            request_scan();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT: {
        uint16_t handle = event->disconnect.conn.conn_handle;
        bool found = false;
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (sensors[i].connected && sensors[i].conn_handle == handle) {
                ESP_LOGE(TAG, "Node %d DISCONNECTED (reason=%d)",
                         sensors[i].node_id,
                         event->disconnect.reason);
                memset(&sensors[i], 0, sizeof(sensor_t));
                found = true;
                break;
            }
        }
        // [FIX] Handle the case where disconnect fires before GATT discovery
        // finished assigning the slot cleanly. The slot may still have the
        // conn_handle set but node_id = 0. Clear it by handle regardless.
        if (!found) {
            for (int i = 0; i < MAX_SENSORS; i++) {
                if (sensors[i].conn_handle == handle) {
                    ESP_LOGE(TAG, "Unknown node DISCONNECTED (conn=%d, reason=%d)",
                             handle, event->disconnect.reason);
                    memset(&sensors[i], 0, sizeof(sensor_t));
                    break;
                }
            }
        }
        // count is derived from array — no manual decrement needed
        request_scan();
        return 0;
    }

    case BLE_GAP_EVENT_NOTIFY_RX: {
        // [FIX] Match on conn_handle, NOT attr_handle. All 6 sensors run
        // identical firmware so they all report the same attr_handle value.
        // Matching on attr_handle always resolves to the first slot — every
        // other node never gets its answer_received flag set.
        uint16_t conn = event->notify_rx.conn_handle;
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (sensors[i].connected && sensors[i].conn_handle == conn) {
                uint8_t data[2];
                ble_hs_mbuf_to_flat(event->notify_rx.om, data, 2, NULL);
                sensors[i].received_answer = data[1];
                sensors[i].answer_received = true;
                ESP_LOGI(TAG, "Response from Node %d: %d", sensors[i].node_id, data[1]);
                break;
            }
        }
        return 0;
    }
    }
    return 0;
}

// ── Scan control ────────────────────────────────────────────

// [FIX] request_scan() sets a flag instead of calling ble_gap_disc() directly.
// The actual scan start is deferred to the test_task loop, which runs in a
// safe context where no GAP/GATT procedure is in flight.
static void request_scan(void)
{
    scan_pending = true;
}

static void do_scan(void)
{
    struct ble_gap_disc_params params = {0};
    params.filter_duplicates = 1;
    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc == 0) {
        scan_pending = false;
        ESP_LOGI(TAG, "Scan started");
    } else {
        ESP_LOGW(TAG, "Scan start failed rc=%d, will retry", rc);
        // Leave scan_pending = true so the loop retries next iteration
    }
}

static void ble_app_on_sync(void)
{
    request_scan();
}

// ── Test task ───────────────────────────────────────────────

static void test_task(void *param)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));

        // [FIX] Process pending scan requests here, in task context,
        // not inside interrupt-level GAP callbacks.
        if (scan_pending && !ble_gap_conn_active() && !ble_gap_disc_active()) {
            do_scan();
        }

        // Count ready sensors
        int ready = discovered_count();

        if (ready < MAX_SENSORS) {
            ESP_LOGI(TAG, "Waiting for all sensors... (%d/6 ready)", ready);
            continue;
        }

        // ── All 6 ready: run test ──

        num1            = (esp_random() % 10) + 1;
        num2            = (esp_random() % 10) + 1;
        expected_answer = num1 + num2;

        // Reset flags
        for (int i = 0; i < MAX_SENSORS; i++)
            sensors[i].answer_received = false;

        // Send command to all nodes
        uint8_t cmd[2] = {num1, num2};
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (sensors[i].connected && sensors[i].discovered) {
                ble_gattc_write_no_rsp_flat(sensors[i].conn_handle,
                                            sensors[i].command_handle,
                                            cmd, 2);
            }
        }

        ESP_LOGI(TAG, "Sent: %d + %d = %d (expected)", num1, num2, expected_answer);

        // Wait for responses
        vTaskDelay(pdMS_TO_TICKS(2000));

        // Print results
        printf("\n---------- Nodes and responses ----------\n");
        for (int i = 0; i < MAX_SENSORS; i++) {
            if (!sensors[i].connected || !sensors[i].discovered) continue;
            if (sensors[i].answer_received) {
                bool valid = (sensors[i].received_answer == expected_answer);
                printf("Node: %d  Answer: %d  Valid? %s\n",
                       sensors[i].node_id,
                       sensors[i].received_answer,
                       valid ? "Yes" : "No");
            } else {
                printf("Node: %d  Answer: TIMEOUT\n", sensors[i].node_id);
            }
        }
        printf("-----------------------------------------\n\n");

        // [FIX] 5s gap between test rounds to avoid flooding the bus.
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

// ── Boilerplate ─────────────────────────────────────────────

static void host_task(void *param) { nimble_port_run(); }

void app_main(void)
{
    nvs_flash_init();
    memset(sensors, 0, sizeof(sensors));

    nimble_port_init();
    ble_hs_cfg.sync_cb = ble_app_on_sync;
    ble_svc_gap_init();

    xTaskCreate(test_task, "test", 4096, NULL, 5, NULL);
    nimble_port_freertos_init(host_task);
}