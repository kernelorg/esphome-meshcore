// Companion protocol transport over BLE (as MeshCore's SerialBLEInterface), on the ESP-IDF NimBLE host
#include "meshcore.h"

#ifdef USE_MESHCORE_BLE

#include "esphome/core/log.h"
#include "esphome/core/hal.h"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <nimble/nimble_port.h>
#include <nimble/nimble_port_freertos.h>
#include <host/ble_hs.h>
#include <host/util/util.h>
#include <services/gap/ble_svc_gap.h>
#include <services/gatt/ble_svc_gatt.h>

#include <deque>

extern "C" void ble_store_config_init(void);

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore.ble";

static constexpr uint32_t WRITE_MIN_INTERVAL_MS = 60;  // as upstream: space notifications apart
static constexpr size_t TX_QUEUE_MAX = 48;
static constexpr size_t RX_QUEUE_LEN = 8;
static constexpr uint32_t ADV_RESTART_DELAY_MS = 1000;

// Nordic UART service, as MeshCore (little-endian byte order)
static const ble_uuid128_t NUS_SERVICE =
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E);
static const ble_uuid128_t NUS_RX =  // app writes here
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E);
static const ble_uuid128_t NUS_TX =  // node notifies here
    BLE_UUID128_INIT(0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E);

struct RxFrame {
  uint8_t len;
  uint8_t buf[MAX_FRAME_SIZE];
};

// NimBLE runs its own task and calls back through C functions: the state they share with the
// ESPHome loop lives here
static struct {
  BleTransport *self{nullptr};
  QueueHandle_t rx_q{nullptr};
  uint16_t tx_handle{0};
  volatile uint16_t conn{BLE_HS_CONN_HANDLE_NONE};
  volatile bool encrypted{false};
  volatile bool subscribed{false};
  volatile bool adv_restart{false};
  volatile bool synced{false};
  uint8_t own_addr_type{0};
  std::string name;
  uint32_t pin{123456};
} g;

static std::deque<RxFrame> tx_q;  // ESPHome loop only
static uint32_t last_write = 0;
static uint32_t adv_restart_at = 0;

static void start_advertising();

static int nus_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg) {
  if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
    RxFrame f;
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0 || len > MAX_FRAME_SIZE)
      return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    uint16_t out = 0;
    ble_hs_mbuf_to_flat(ctxt->om, f.buf, sizeof(f.buf), &out);
    f.len = out;
    if (xQueueSend(g.rx_q, &f, 0) != pdTRUE)
      return BLE_ATT_ERR_PREPARE_QUEUE_FULL;
    return 0;
  }
  if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
    return 0;  // nothing to read; frames go out as notifications
  return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def NUS_CHRS[] = {
    {
        .uuid = &NUS_RX.u,
        .access_cb = nus_access,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC |
                 BLE_GATT_CHR_F_WRITE_AUTHEN,
    },
    {
        .uuid = &NUS_TX.u,
        .access_cb = nus_access,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN,
        .val_handle = &g.tx_handle,
    },
    {0},
};

static const struct ble_gatt_svc_def NUS_SVCS[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &NUS_SERVICE.u,
        .characteristics = NUS_CHRS,
    },
    {0},
};

static int gap_event(struct ble_gap_event *event, void *arg) {
  struct ble_gap_conn_desc desc;
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
      if (event->connect.status == 0) {
        g.conn = event->connect.conn_handle;
        g.encrypted = false;
        g.subscribed = false;
        if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0)
          ESP_LOGI(TAG, "Connected (interval %u x1.25 ms, timeout %u x10 ms)", desc.conn_itvl,
                   desc.supervision_timeout);
        ble_gap_security_initiate(event->connect.conn_handle);  // pair a new phone, re-encrypt a bonded one
      } else {
        g.adv_restart = true;
      }
      return 0;
    case BLE_GAP_EVENT_DISCONNECT:
      ESP_LOGI(TAG, "Disconnected (reason 0x%x)", event->disconnect.reason);
      g.conn = BLE_HS_CONN_HANDLE_NONE;
      g.encrypted = false;
      g.subscribed = false;
      g.adv_restart = true;
      return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
      g.adv_restart = true;
      return 0;
    case BLE_GAP_EVENT_ENC_CHANGE:
      if (event->enc_change.status == 0 && ble_gap_conn_find(event->enc_change.conn_handle, &desc) == 0 &&
          desc.sec_state.encrypted && desc.sec_state.authenticated) {
        g.encrypted = true;
        ESP_LOGI(TAG, "Link encrypted (%s)", desc.sec_state.bonded ? "bonded" : "new bond");
      } else {
        ESP_LOGW(TAG, "Pairing failed (status %d), disconnecting", event->enc_change.status);
        ble_gap_terminate(event->enc_change.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
      }
      return 0;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
      // the phone lost its bond: forget ours and pair again
      if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0)
        ble_store_util_delete_peer(&desc.peer_id_addr);
      return BLE_GAP_REPEAT_PAIRING_RETRY;
    case BLE_GAP_EVENT_PASSKEY_ACTION: {
      struct ble_sm_io pkey = {};
      pkey.action = event->passkey.params.action;
      if (pkey.action == BLE_SM_IOACT_DISP) {
        pkey.passkey = g.pin;  // the phone asks for this PIN
        ESP_LOGI(TAG, "Pairing: enter PIN %06" PRIu32 " on the phone", g.pin);
      } else if (pkey.action == BLE_SM_IOACT_NUMCMP) {
        pkey.numcmp_accept = 1;
      }
      ble_sm_inject_io(event->passkey.conn_handle, &pkey);
      return 0;
    }
    case BLE_GAP_EVENT_SUBSCRIBE:
      if (event->subscribe.attr_handle == g.tx_handle) {
        g.subscribed = event->subscribe.cur_notify;
        ESP_LOGD(TAG, "Notifications %s", g.subscribed ? "on" : "off");
      }
      return 0;
    case BLE_GAP_EVENT_CONN_UPDATE:
      if (ble_gap_conn_find(event->conn_update.conn_handle, &desc) == 0)
        ESP_LOGD(TAG, "Connection update (status %d): interval %u x1.25 ms, latency %u, timeout %u x10 ms",
                 event->conn_update.status, desc.conn_itvl, desc.conn_latency, desc.supervision_timeout);
      return 0;
    case BLE_GAP_EVENT_CONN_UPDATE_REQ:
      ESP_LOGD(TAG, "Phone asks for interval %u-%u, timeout %u", event->conn_update_req.peer_params->itvl_min,
               event->conn_update_req.peer_params->itvl_max, event->conn_update_req.peer_params->supervision_timeout);
      return 0;
    case BLE_GAP_EVENT_MTU:
      ESP_LOGI(TAG, "MTU %u", event->mtu.value);
      return 0;
    default:
      return 0;
  }
}

static void start_advertising() {
  if (!g.synced || g.conn != BLE_HS_CONN_HANDLE_NONE || ble_gap_adv_active())
    return;
  struct ble_hs_adv_fields fields = {};
  fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  fields.uuids128 = &NUS_SERVICE;
  fields.num_uuids128 = 1;
  fields.uuids128_is_complete = 1;
  int rc = ble_gap_adv_set_fields(&fields);
  if (rc != 0) {
    ESP_LOGW(TAG, "adv fields: %d", rc);
    return;
  }
  struct ble_hs_adv_fields rsp = {};  // the name does not fit next to a 128-bit UUID
  rsp.name = (const uint8_t *) g.name.c_str();
  rsp.name_len = g.name.size();
  rsp.name_is_complete = 1;
  ble_gap_adv_rsp_set_fields(&rsp);
  struct ble_gap_adv_params params = {};
  params.conn_mode = BLE_GAP_CONN_MODE_UND;
  params.disc_mode = BLE_GAP_DISC_MODE_GEN;
  rc = ble_gap_adv_start(g.own_addr_type, nullptr, BLE_HS_FOREVER, &params, gap_event, nullptr);
  if (rc != 0 && rc != BLE_HS_EALREADY)
    ESP_LOGW(TAG, "adv start: %d", rc);
}

static void on_sync() {
  ble_hs_util_ensure_addr(0);
  ble_hs_id_infer_auto(0, &g.own_addr_type);
  g.synced = true;
  g.adv_restart = true;
}

static void on_reset(int reason) {
  g.synced = false;
  ESP_LOGW(TAG, "NimBLE reset, reason %d", reason);
}

static void host_task(void *param) {
  nimble_port_run();
  nimble_port_freertos_deinit();
}

void BleTransport::setup() {
  g.self = this;
  g.name = this->name_;
  g.pin = this->pin_;
  g.rx_q = xQueueCreate(RX_QUEUE_LEN, sizeof(RxFrame));

  esp_err_t err = nimble_port_init();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "nimble_port_init failed: %d", err);
    return;
  }
  ble_hs_cfg.sync_cb = on_sync;
  ble_hs_cfg.reset_cb = on_reset;
  ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
  // static PIN: we "display" it, the phone enters it (as upstream's setStaticPIN + SC/MITM/bond)
  ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
  ble_hs_cfg.sm_bonding = 1;
  ble_hs_cfg.sm_mitm = 1;
  ble_hs_cfg.sm_sc = 1;
  ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

  ble_svc_gap_init();
  ble_svc_gatt_init();
  int rc = ble_gatts_count_cfg(NUS_SVCS);
  if (rc == 0)
    rc = ble_gatts_add_svcs(NUS_SVCS);
  if (rc != 0) {
    ESP_LOGE(TAG, "GATT service registration failed: %d", rc);
    return;
  }
  ble_svc_gap_device_name_set(g.name.c_str());
  ble_store_config_init();  // bonds kept in NVS
  nimble_port_freertos_init(host_task);
  ESP_LOGI(TAG, "Advertising as '%s'", g.name.c_str());
}

bool BleTransport::connected() const {
  return g.conn != BLE_HS_CONN_HANDLE_NONE && g.encrypted && g.subscribed;
}

bool BleTransport::busy() const { return tx_q.size() > 1; }

void BleTransport::write_frame(const uint8_t *data, size_t len) {
  if (!this->connected() || len == 0 || len > MAX_FRAME_SIZE)
    return;
  if (tx_q.size() >= TX_QUEUE_MAX) {
    ESP_LOGW(TAG, "TX queue full, frame dropped");
    return;
  }
  RxFrame f;
  f.len = len;
  memcpy(f.buf, data, len);
  tx_q.push_back(f);
}

size_t BleTransport::loop(uint8_t *dest) {
  uint32_t now = millis();
  if (g.adv_restart) {
    g.adv_restart = false;
    adv_restart_at = now + ADV_RESTART_DELAY_MS;
  }
  if (adv_restart_at != 0 && (int32_t) (now - adv_restart_at) >= 0) {
    adv_restart_at = 0;
    start_advertising();
  }
  if (!this->connected()) {
    tx_q.clear();
  } else if (!tx_q.empty() && now - last_write >= WRITE_MIN_INTERVAL_MS) {
    const RxFrame &f = tx_q.front();
    uint16_t mtu = ble_att_mtu(g.conn);
    if (mtu != 0 && f.len + 3 > mtu)
      ESP_LOGW(TAG, "Frame of %u bytes does not fit MTU %u (the app should request a larger MTU)", f.len, mtu);
    struct os_mbuf *om = ble_hs_mbuf_from_flat(f.buf, f.len);
    if (om != nullptr && ble_gatts_notify_custom(g.conn, g.tx_handle, om) == 0) {
      tx_q.pop_front();
      last_write = now;
    }
  }
  RxFrame f;
  if (g.rx_q != nullptr && xQueueReceive(g.rx_q, &f, 0) == pdTRUE) {
    memcpy(dest, f.buf, f.len);
    return f.len;
  }
  return 0;
}

}  // namespace meshcore
}  // namespace esphome

#endif  // USE_MESHCORE_BLE
