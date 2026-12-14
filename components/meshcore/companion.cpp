// MeshCore companion protocol (what the MeshCore apps speak), after examples/companion_radio/MyMesh.cpp,
// plus the BaseChatMesh callbacks that feed it and the ESPHome automations.
#include "meshcore.h"

#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include "esphome/components/network/util.h"
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif

#include <helpers/AdvertDataHelpers.h>
#include <helpers/TxtDataHelpers.h>

#include <cmath>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore";

// protocol version this implementation follows (MeshCore companion v1.19)
static constexpr uint8_t FIRMWARE_VER_CODE = 14;
static constexpr const char *FIRMWARE_VERSION = "v1.19.0-esphome";
#ifdef MESHCORE_BUILD_DATE
static constexpr const char *FIRMWARE_BUILD_DATE = MESHCORE_BUILD_DATE;
#else
static constexpr const char *FIRMWARE_BUILD_DATE = __DATE__;
#endif
static constexpr int8_t MAX_LORA_TX_POWER = 22;
static constexpr size_t OFFLINE_QUEUE_SIZE = 32;
static constexpr size_t MAX_SIGN_DATA_LEN = 8 * 1024;

enum : uint8_t {
  CMD_APP_START = 1,
  CMD_SEND_TXT_MSG = 2,
  CMD_SEND_CHANNEL_TXT_MSG = 3,
  CMD_GET_CONTACTS = 4,
  CMD_GET_DEVICE_TIME = 5,
  CMD_SET_DEVICE_TIME = 6,
  CMD_SEND_SELF_ADVERT = 7,
  CMD_SET_ADVERT_NAME = 8,
  CMD_ADD_UPDATE_CONTACT = 9,
  CMD_SYNC_NEXT_MESSAGE = 10,
  CMD_SET_RADIO_PARAMS = 11,
  CMD_SET_RADIO_TX_POWER = 12,
  CMD_RESET_PATH = 13,
  CMD_SET_ADVERT_LATLON = 14,
  CMD_REMOVE_CONTACT = 15,
  CMD_SHARE_CONTACT = 16,
  CMD_EXPORT_CONTACT = 17,
  CMD_IMPORT_CONTACT = 18,
  CMD_REBOOT = 19,
  CMD_GET_BATT_AND_STORAGE = 20,
  CMD_SET_TUNING_PARAMS = 21,
  CMD_DEVICE_QUERY = 22,
  CMD_EXPORT_PRIVATE_KEY = 23,
  CMD_IMPORT_PRIVATE_KEY = 24,
  CMD_SEND_RAW_DATA = 25,
  CMD_SEND_LOGIN = 26,
  CMD_SEND_STATUS_REQ = 27,
  CMD_HAS_CONNECTION = 28,
  CMD_LOGOUT = 29,
  CMD_GET_CONTACT_BY_KEY = 30,
  CMD_GET_CHANNEL = 31,
  CMD_SET_CHANNEL = 32,
  CMD_SIGN_START = 33,
  CMD_SIGN_DATA = 34,
  CMD_SIGN_FINISH = 35,
  CMD_SEND_TRACE_PATH = 36,
  CMD_SET_DEVICE_PIN = 37,
  CMD_SET_OTHER_PARAMS = 38,
  CMD_SEND_TELEMETRY_REQ = 39,
  CMD_GET_CUSTOM_VARS = 40,
  CMD_SET_CUSTOM_VAR = 41,
  CMD_GET_ADVERT_PATH = 42,
  CMD_GET_TUNING_PARAMS = 43,
  CMD_SEND_BINARY_REQ = 50,
  CMD_FACTORY_RESET = 51,
  CMD_SEND_PATH_DISCOVERY_REQ = 52,
  CMD_SET_FLOOD_SCOPE_KEY = 54,
  CMD_SEND_CONTROL_DATA = 55,
  CMD_GET_STATS = 56,
  CMD_SEND_ANON_REQ = 57,
  CMD_SET_AUTOADD_CONFIG = 58,
  CMD_GET_AUTOADD_CONFIG = 59,
  CMD_GET_ALLOWED_REPEAT_FREQ = 60,
  CMD_SET_PATH_HASH_MODE = 61,
  CMD_SEND_CHANNEL_DATA = 62,
  CMD_SET_DEFAULT_FLOOD_SCOPE = 63,
  CMD_GET_DEFAULT_FLOOD_SCOPE = 64,
  CMD_SEND_RAW_PACKET = 65,
  CMD_RUN_CLI_COMMAND = 66,
};

enum : uint8_t {
  RESP_CODE_OK = 0,
  RESP_CODE_ERR = 1,
  RESP_CODE_CONTACTS_START = 2,
  RESP_CODE_CONTACT = 3,
  RESP_CODE_END_OF_CONTACTS = 4,
  RESP_CODE_SELF_INFO = 5,
  RESP_CODE_SENT = 6,
  RESP_CODE_CONTACT_MSG_RECV = 7,
  RESP_CODE_CHANNEL_MSG_RECV = 8,
  RESP_CODE_CURR_TIME = 9,
  RESP_CODE_NO_MORE_MESSAGES = 10,
  RESP_CODE_EXPORT_CONTACT = 11,
  RESP_CODE_BATT_AND_STORAGE = 12,
  RESP_CODE_DEVICE_INFO = 13,
  RESP_CODE_PRIVATE_KEY = 14,
  RESP_CODE_DISABLED = 15,
  RESP_CODE_CONTACT_MSG_RECV_V3 = 16,
  RESP_CODE_CHANNEL_MSG_RECV_V3 = 17,
  RESP_CODE_CHANNEL_INFO = 18,
  RESP_CODE_SIGN_START = 19,
  RESP_CODE_SIGNATURE = 20,
  RESP_CODE_CUSTOM_VARS = 21,
  RESP_CODE_ADVERT_PATH = 22,
  RESP_CODE_TUNING_PARAMS = 23,
  RESP_CODE_STATS = 24,
  RESP_CODE_AUTOADD_CONFIG = 25,
  RESP_ALLOWED_REPEAT_FREQ = 26,
  RESP_CODE_CHANNEL_DATA_RECV = 27,
  RESP_CODE_DEFAULT_FLOOD_SCOPE = 28,
  RESP_CODE_CLI_REPLY = 29,
};

enum : uint8_t {
  PUSH_CODE_ADVERT = 0x80,
  PUSH_CODE_PATH_UPDATED = 0x81,
  PUSH_CODE_SEND_CONFIRMED = 0x82,
  PUSH_CODE_MSG_WAITING = 0x83,
  PUSH_CODE_RAW_DATA = 0x84,
  PUSH_CODE_LOGIN_SUCCESS = 0x85,
  PUSH_CODE_LOGIN_FAIL = 0x86,
  PUSH_CODE_STATUS_RESPONSE = 0x87,
  PUSH_CODE_LOG_RX_DATA = 0x88,
  PUSH_CODE_TRACE_DATA = 0x89,
  PUSH_CODE_NEW_ADVERT = 0x8A,
  PUSH_CODE_TELEMETRY_RESPONSE = 0x8B,
  PUSH_CODE_BINARY_RESPONSE = 0x8C,
  PUSH_CODE_PATH_DISCOVERY_RESPONSE = 0x8D,
  PUSH_CODE_CONTROL_DATA = 0x8E,
  PUSH_CODE_CONTACT_DELETED = 0x8F,
  PUSH_CODE_CONTACTS_FULL = 0x90,
};

enum : uint8_t {
  ERR_CODE_UNSUPPORTED_CMD = 1,
  ERR_CODE_NOT_FOUND = 2,
  ERR_CODE_TABLE_FULL = 3,
  ERR_CODE_BAD_STATE = 4,
  ERR_CODE_FILE_IO_ERROR = 5,
  ERR_CODE_ILLEGAL_ARG = 6,
};

static constexpr uint8_t STATS_TYPE_CORE = 0;
static constexpr uint8_t STATS_TYPE_RADIO = 1;
static constexpr uint8_t STATS_TYPE_PACKETS = 2;
static constexpr uint8_t REQ_TYPE_GET_TELEMETRY_DATA = 0x03;
static constexpr uint8_t TELEM_PERM_BASE = 0x01;
static constexpr size_t TELEMETRY_MAX = 128;  // LPP bytes in a telemetry reply
static constexpr uint8_t AUTO_ADD_CHAT = 1 << 1;
static constexpr uint8_t AUTO_ADD_REPEATER = 1 << 2;
static constexpr uint8_t AUTO_ADD_ROOM_SERVER = 1 << 3;
static constexpr uint8_t AUTO_ADD_SENSOR = 1 << 4;

static std::string hex_prefix(const uint8_t *key, size_t len = 4) {
  char buf[2 * 8 + 1];
  len = std::min<size_t>(len, 8);
  mesh::Utils::toHex(buf, key, len);
  return buf;
}

static const char *adv_type_name(uint8_t type) {
  switch (type) {
    case ADV_TYPE_CHAT:
      return "chat";
    case ADV_TYPE_REPEATER:
      return "repeater";
    case ADV_TYPE_ROOM:
      return "room";
    case ADV_TYPE_SENSOR:
      return "sensor";
    default:
      return "?";
  }
}

// ---------------------------------------------------------------- frame helpers

void EsphomeMesh::write_ok_() {
  uint8_t b = RESP_CODE_OK;
  this->write_(&b, 1);
}

void EsphomeMesh::write_err_(uint8_t code) {
  uint8_t b[2] = {RESP_CODE_ERR, code};
  this->write_(b, 2);
}

void EsphomeMesh::write_contact_(uint8_t code, const ContactInfo &contact) {
  int i = 0;
  this->out_[i++] = code;
  memcpy(&this->out_[i], contact.id.pub_key, PUB_KEY_SIZE);
  i += PUB_KEY_SIZE;
  this->out_[i++] = contact.type;
  this->out_[i++] = contact.flags;
  this->out_[i++] = contact.out_path_len;
  memcpy(&this->out_[i], contact.out_path, MAX_PATH_SIZE);
  i += MAX_PATH_SIZE;
  memset(&this->out_[i], 0, 32);
  strncpy((char *) &this->out_[i], contact.name, 31);
  i += 32;
  memcpy(&this->out_[i], &contact.last_advert_timestamp, 4);
  i += 4;
  memcpy(&this->out_[i], &contact.gps_lat, 4);
  i += 4;
  memcpy(&this->out_[i], &contact.gps_lon, 4);
  i += 4;
  memcpy(&this->out_[i], &contact.lastmod, 4);
  i += 4;
  this->write_(this->out_, i);
}

void EsphomeMesh::write_sent_(int result, uint32_t tag, uint32_t est_timeout) {
  this->out_[0] = RESP_CODE_SENT;
  this->out_[1] = result == MSG_SEND_SENT_FLOOD ? 1 : 0;
  memcpy(&this->out_[2], &tag, 4);
  memcpy(&this->out_[6], &est_timeout, 4);
  this->write_(this->out_, 10);
}

void EsphomeMesh::update_contact_from_frame_(ContactInfo &c, uint32_t &last_mod, const uint8_t *frame, size_t len) {
  size_t i = 1;
  memcpy(c.id.pub_key, &frame[i], PUB_KEY_SIZE);
  i += PUB_KEY_SIZE;
  c.type = frame[i++];
  c.flags = frame[i++];
  c.out_path_len = frame[i++];
  memcpy(c.out_path, &frame[i], MAX_PATH_SIZE);
  i += MAX_PATH_SIZE;
  memcpy(c.name, &frame[i], 32);
  c.name[31] = 0;
  i += 32;
  memcpy(&c.last_advert_timestamp, &frame[i], 4);
  i += 4;
  if (len >= i + 8) {
    memcpy(&c.gps_lat, &frame[i], 4);
    i += 4;
    memcpy(&c.gps_lon, &frame[i], 4);
    i += 4;
    if (len >= i + 4)
      memcpy(&last_mod, &frame[i], 4);
  }
}

// Messages wait here until the app fetches them (CMD_SYNC_NEXT_MESSAGE); when full, the oldest
// channel message goes first
void EsphomeMesh::queue_frame_(const uint8_t *frame, size_t len) {
  QueuedFrame qf;
  qf.len = std::min<size_t>(len, sizeof(qf.buf));
  memcpy(qf.buf, frame, qf.len);
  qf.channel = frame[0] == RESP_CODE_CHANNEL_MSG_RECV || frame[0] == RESP_CODE_CHANNEL_MSG_RECV_V3 ||
               frame[0] == RESP_CODE_CHANNEL_DATA_RECV;
  if (this->offline_q_.size() >= OFFLINE_QUEUE_SIZE) {
    auto it = std::find_if(this->offline_q_.begin(), this->offline_q_.end(),
                           [](const QueuedFrame &f) { return f.channel; });
    if (it != this->offline_q_.end()) {
      this->offline_q_.erase(it);
    } else {
      this->offline_q_.pop_front();
    }
  }
  this->offline_q_.push_back(qf);
  if (this->app_connected_()) {
    uint8_t b = PUSH_CODE_MSG_WAITING;
    this->write_(&b, 1);
  }
}

void EsphomeMesh::queue_contact_msg_(const ContactInfo &from, uint8_t txt_type, mesh::Packet *pkt, uint32_t ts,
                                     const uint8_t *extra, int extra_len, const char *text) {
  int i = 0;
  if (this->app_ver_ >= 3) {
    this->out_[i++] = RESP_CODE_CONTACT_MSG_RECV_V3;
    this->out_[i++] = (int8_t) (pkt->getSNR() * 4);
    this->out_[i++] = 0;
    this->out_[i++] = 0;
  } else {
    this->out_[i++] = RESP_CODE_CONTACT_MSG_RECV;
  }
  memcpy(&this->out_[i], from.id.pub_key, 6);
  i += 6;
  this->out_[i++] = pkt->isRouteFlood() ? pkt->path_len : 0xFF;
  this->out_[i++] = txt_type;
  memcpy(&this->out_[i], &ts, 4);
  i += 4;
  if (extra_len > 0) {
    memcpy(&this->out_[i], extra, extra_len);
    i += extra_len;
  }
  int tlen = std::min<int>(strlen(text), MAX_FRAME_SIZE - i);
  memcpy(&this->out_[i], text, tlen);
  i += tlen;
  this->queue_frame_(this->out_, i);
}

void EsphomeMesh::track_ack(uint32_t ack, ContactInfo *contact) {
  if (ack == 0)
    return;
  this->acks_[this->next_ack_] = {ack, (uint32_t) this->_ms->getMillis(), contact};
  this->next_ack_ = (this->next_ack_ + 1) % ACK_TABLE_SIZE;
}

// ---------------------------------------------------------------- mesh callbacks

bool EsphomeMesh::shouldAutoAddContactType(uint8_t type) const {
  if ((this->manual_add_contacts_ & 1) == 0)
    return true;
  uint8_t bit = 0;
  switch (type) {
    case ADV_TYPE_CHAT:
      bit = AUTO_ADD_CHAT;
      break;
    case ADV_TYPE_REPEATER:
      bit = AUTO_ADD_REPEATER;
      break;
    case ADV_TYPE_ROOM:
      bit = AUTO_ADD_ROOM_SERVER;
      break;
    case ADV_TYPE_SENSOR:
      bit = AUTO_ADD_SENSOR;
      break;
    default:
      return false;
  }
  return (this->autoadd_config_ & bit) != 0;
}

void EsphomeMesh::onContactOverwrite(const uint8_t *pub_key) {
  this->parent_->contacts_changed();
  if (this->app_connected_()) {
    this->out_[0] = PUSH_CODE_CONTACT_DELETED;
    memcpy(&this->out_[1], pub_key, PUB_KEY_SIZE);
    this->write_(this->out_, 1 + PUB_KEY_SIZE);
  }
}

void EsphomeMesh::onContactsFull() {
  ESP_LOGW(TAG, "Contact table full");
  if (this->app_connected_()) {
    uint8_t b = PUSH_CODE_CONTACTS_FULL;
    this->write_(&b, 1);
  }
}

void EsphomeMesh::onDiscoveredContact(ContactInfo &contact, bool is_new, uint8_t path_len, const uint8_t *path) {
  // with manual adding (app setting), a new node is only discovered and not put into the contacts
  bool added = this->lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE) != nullptr;
  ESP_LOGI(TAG, "%s %s '%s' [%s], %u hop(s)",
           !is_new ? "Advert from" : (added ? "New" : "Discovered (not added to contacts)"),
           adv_type_name(contact.type), contact.name, hex_prefix(contact.id.pub_key).c_str(), (unsigned) (path_len & 63));
  if (this->app_connected_()) {
    if (is_new) {
      this->write_contact_(PUSH_CODE_NEW_ADVERT, contact);
    } else {
      this->out_[0] = PUSH_CODE_ADVERT;
      memcpy(&this->out_[1], contact.id.pub_key, PUB_KEY_SIZE);
      this->write_(this->out_, 1 + PUB_KEY_SIZE);
    }
  }
  // inbound path of the advert, for CMD_GET_ADVERT_PATH
  if (path != nullptr && mesh::Packet::isValidPathLen(path_len)) {
    AdvertPath *p = &this->advert_paths_[0];
    uint32_t oldest = UINT32_MAX;
    for (auto &ap : this->advert_paths_) {
      if (memcmp(ap.prefix, contact.id.pub_key, sizeof(ap.prefix)) == 0) {
        p = &ap;
        break;
      }
      if (ap.recv_timestamp < oldest) {
        oldest = ap.recv_timestamp;
        p = &ap;
      }
    }
    memcpy(p->prefix, contact.id.pub_key, sizeof(p->prefix));
    strncpy(p->name, contact.name, sizeof(p->name) - 1);
    p->recv_timestamp = this->getRTCClock()->getCurrentTime();
    p->path_len = mesh::Packet::copyPath(p->path, path, path_len);
  }
  this->parent_->contacts_changed(!is_new);  // a known contact's refreshed advert can wait
}

void EsphomeMesh::onContactPathUpdated(const ContactInfo &contact) {
  ESP_LOGD(TAG, "Path to '%s' updated (%u hop(s))", contact.name, (unsigned) (contact.out_path_len & 63));
  this->out_[0] = PUSH_CODE_PATH_UPDATED;
  memcpy(&this->out_[1], contact.id.pub_key, PUB_KEY_SIZE);
  this->write_(this->out_, 1 + PUB_KEY_SIZE);
  this->parent_->contacts_changed();
}

ContactInfo *EsphomeMesh::processAck(const uint8_t *data) {
  for (auto &e : this->acks_) {
    if (e.ack != 0 && memcmp(data, &e.ack, 4) == 0) {
      uint32_t trip = this->_ms->getMillis() - e.sent;
      ESP_LOGI(TAG, "Message delivered (ACK %08" PRIx32 ", %" PRIu32 " ms)", e.ack, trip);
      this->out_[0] = PUSH_CODE_SEND_CONFIRMED;
      memcpy(&this->out_[1], data, 4);
      memcpy(&this->out_[5], &trip, 4);
      this->write_(this->out_, 9);
      e.ack = 0;  // the same ACK can arrive more than once
      return e.contact;
    }
  }
  return this->checkConnectionsAck(data);
}

void EsphomeMesh::onMessageRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                                const char *text) {
  ESP_LOGI(TAG, "Message from '%s': %s", contact.name, text);
  this->markConnectionActive(contact);
  this->queue_contact_msg_(contact, TXT_TYPE_PLAIN, pkt, sender_timestamp, nullptr, 0, text);
  this->parent_->on_message(contact.name, "", text);
}

void EsphomeMesh::onCommandDataRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                                    const char *text) {
  this->markConnectionActive(contact);
  this->queue_contact_msg_(contact, TXT_TYPE_CLI_DATA, pkt, sender_timestamp, nullptr, 0, text);
}

void EsphomeMesh::onCLICommandRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                                   const char *text, char *reply) {
  this->markConnectionActive(contact);
  this->queue_contact_msg_(contact, TXT_TYPE_CLI_COMMAND, pkt, sender_timestamp, nullptr, 0, text);
}

void EsphomeMesh::onSignedMessageRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                                      const uint8_t *sender_prefix, const char *text) {
  ESP_LOGI(TAG, "Room '%s' [%s]: %s", contact.name, hex_prefix(sender_prefix).c_str(), text);
  this->markConnectionActive(contact);
  this->parent_->contacts_changed();  // sync_since moved
  this->queue_contact_msg_(contact, TXT_TYPE_SIGNED_PLAIN, pkt, sender_timestamp, sender_prefix, 4, text);
  this->parent_->on_message(contact.name, "", text);
}

void EsphomeMesh::onChannelMessageRecv(const mesh::GroupChannel &channel, mesh::Packet *pkt, uint32_t timestamp,
                                       const char *text) {
  int idx = this->findChannelIdx(channel);
  std::string name = "?";
  ChannelDetails details;
  if (idx >= 0 && this->getChannel(idx, details))
    name = details.name;

  int i = 0;
  if (this->app_ver_ >= 3) {
    this->out_[i++] = RESP_CODE_CHANNEL_MSG_RECV_V3;
    this->out_[i++] = (int8_t) (pkt->getSNR() * 4);
    this->out_[i++] = 0;
    this->out_[i++] = 0;
  } else {
    this->out_[i++] = RESP_CODE_CHANNEL_MSG_RECV;
  }
  this->out_[i++] = (uint8_t) idx;
  this->out_[i++] = pkt->isRouteFlood() ? pkt->path_len : 0xFF;
  this->out_[i++] = TXT_TYPE_PLAIN;
  memcpy(&this->out_[i], &timestamp, 4);
  i += 4;
  int tlen = std::min<int>(strlen(text), MAX_FRAME_SIZE - i);
  memcpy(&this->out_[i], text, tlen);
  i += tlen;
  this->queue_frame_(this->out_, i);

  // channel text is "<sender>: <message>"
  std::string sender, msg = text;
  const char *sep = strstr(text, ": ");
  if (sep != nullptr) {
    sender.assign(text, sep - text);
    msg = sep + 2;
  }
  ESP_LOGI(TAG, "[%s] %s: %s (%u hop(s))", name.c_str(), sender.c_str(), msg.c_str(),
           (unsigned) pkt->getPathHashCount());
  this->parent_->on_message(sender, name, msg);
}

void EsphomeMesh::onChannelDataRecv(const mesh::GroupChannel &channel, mesh::Packet *pkt, uint16_t data_type,
                                    const uint8_t *data, size_t data_len) {
  int i = 0;
  this->out_[i++] = RESP_CODE_CHANNEL_DATA_RECV;
  this->out_[i++] = (int8_t) (pkt->getSNR() * 4);
  this->out_[i++] = 0;
  this->out_[i++] = 0;
  this->out_[i++] = (uint8_t) this->findChannelIdx(channel);
  this->out_[i++] = pkt->isRouteFlood() ? pkt->path_len : 0xFF;
  this->out_[i++] = data_type & 0xFF;
  this->out_[i++] = data_type >> 8;
  this->out_[i++] = (uint8_t) data_len;
  size_t n = std::min<size_t>(data_len, MAX_FRAME_SIZE - i);
  memcpy(&this->out_[i], data, n);
  i += n;
  this->queue_frame_(this->out_, i);
}

void EsphomeMesh::onContactResponse(const ContactInfo &contact, const uint8_t *data, uint8_t len) {
  uint32_t tag;
  memcpy(&tag, data, 4);
  int i = 0;
  if (this->pending_login_ && memcmp(&this->pending_login_, contact.id.pub_key, 4) == 0) {
    this->pending_login_ = 0;
    if (memcmp(&data[4], "OK", 2) == 0) {  // legacy repeater login
      this->out_[i++] = PUSH_CODE_LOGIN_SUCCESS;
      this->out_[i++] = 0;
      memcpy(&this->out_[i], contact.id.pub_key, 6);
      i += 6;
    } else if (data[4] == RESP_SERVER_LOGIN_OK) {
      uint16_t keep_alive_secs = ((uint16_t) data[5]) * 16;
      if (keep_alive_secs > 0)
        this->startConnection(contact, keep_alive_secs);
      this->out_[i++] = PUSH_CODE_LOGIN_SUCCESS;
      this->out_[i++] = data[6];
      memcpy(&this->out_[i], contact.id.pub_key, 6);
      i += 6;
      memcpy(&this->out_[i], &tag, 4);
      i += 4;
      this->out_[i++] = data[7];
      this->out_[i++] = data[12];
    } else {
      this->out_[i++] = PUSH_CODE_LOGIN_FAIL;
      this->out_[i++] = 0;
      memcpy(&this->out_[i], contact.id.pub_key, 6);
      i += 6;
    }
    ESP_LOGI(TAG, "Login to '%s': %s", contact.name, this->out_[0] == PUSH_CODE_LOGIN_SUCCESS ? "ok" : "failed");
  } else if (len > 4 && this->pending_status_ && memcmp(&this->pending_status_, contact.id.pub_key, 4) == 0) {
    this->pending_status_ = 0;
    this->out_[i++] = PUSH_CODE_STATUS_RESPONSE;
    this->out_[i++] = 0;
    memcpy(&this->out_[i], contact.id.pub_key, 6);
    i += 6;
    memcpy(&this->out_[i], &data[4], len - 4);
    i += len - 4;
  } else if (len > 4 && tag == this->pending_telemetry_) {
    this->pending_telemetry_ = 0;
    this->out_[i++] = PUSH_CODE_TELEMETRY_RESPONSE;
    this->out_[i++] = 0;
    memcpy(&this->out_[i], contact.id.pub_key, 6);
    i += 6;
    memcpy(&this->out_[i], &data[4], len - 4);
    i += len - 4;
  } else if (len > 4 && tag == this->pending_req_) {
    this->pending_req_ = 0;
    this->out_[i++] = PUSH_CODE_BINARY_RESPONSE;
    this->out_[i++] = 0;
    memcpy(&this->out_[i], &tag, 4);
    i += 4;
    memcpy(&this->out_[i], &data[4], len - 4);
    i += len - 4;
  } else {
    this->out_[i++] = PUSH_CODE_BINARY_RESPONSE;
    this->out_[i++] = 0;
    memcpy(&this->out_[i], data, len);
    i += len;
  }
  this->write_(this->out_, i);
}

bool EsphomeMesh::onContactPathRecv(ContactInfo &from, uint8_t *in_path, uint8_t in_path_len, uint8_t *out_path,
                                    uint8_t out_path_len, uint8_t extra_type, uint8_t *extra, uint8_t extra_len) {
  if (extra_type == PAYLOAD_TYPE_RESPONSE && extra_len > 4) {
    uint32_t tag;
    memcpy(&tag, extra, 4);
    if (tag == this->pending_discovery_) {
      this->pending_discovery_ = 0;
      if (mesh::Packet::isValidPathLen(in_path_len) && mesh::Packet::isValidPathLen(out_path_len)) {
        int i = 0;
        this->out_[i++] = PUSH_CODE_PATH_DISCOVERY_RESPONSE;
        this->out_[i++] = 0;
        memcpy(&this->out_[i], from.id.pub_key, 6);
        i += 6;
        this->out_[i++] = out_path_len;
        i += mesh::Packet::writePath(&this->out_[i], out_path, out_path_len);
        this->out_[i++] = in_path_len;
        i += mesh::Packet::writePath(&this->out_[i], in_path, in_path_len);
        this->write_(this->out_, i);
      }
      return false;  // no reciprocal path
    }
  }
  return BaseChatMesh::onContactPathRecv(from, in_path, in_path_len, out_path, out_path_len, extra_type, extra,
                                         extra_len);
}

void EsphomeMesh::onTraceRecv(mesh::Packet *packet, uint32_t tag, uint32_t auth_code, uint8_t flags,
                              const uint8_t *path_snrs, const uint8_t *path_hashes, uint8_t path_len) {
  uint8_t path_sz = flags & 0x03;
  if (12 + path_len + (path_len >> path_sz) + 1 > sizeof(this->out_) || !this->app_connected_())
    return;
  int i = 0;
  this->out_[i++] = PUSH_CODE_TRACE_DATA;
  this->out_[i++] = 0;
  this->out_[i++] = path_len;
  this->out_[i++] = flags;
  memcpy(&this->out_[i], &tag, 4);
  i += 4;
  memcpy(&this->out_[i], &auth_code, 4);
  i += 4;
  memcpy(&this->out_[i], path_hashes, path_len);
  i += path_len;
  memcpy(&this->out_[i], path_snrs, path_len >> path_sz);
  i += path_len >> path_sz;
  this->out_[i++] = (int8_t) (packet->getSNR() * 4);
  this->write_(this->out_, i);
}

void EsphomeMesh::onRawDataRecv(mesh::Packet *packet) {
  if (packet->payload_len + 4 > sizeof(this->out_) || !this->app_connected_())
    return;
  int i = 0;
  this->out_[i++] = PUSH_CODE_RAW_DATA;
  this->out_[i++] = (int8_t) (this->_radio->getLastSNR() * 4);
  this->out_[i++] = (int8_t) this->_radio->getLastRSSI();
  this->out_[i++] = 0xFF;
  memcpy(&this->out_[i], packet->payload, packet->payload_len);
  i += packet->payload_len;
  this->write_(this->out_, i);
}

void EsphomeMesh::onControlDataRecv(mesh::Packet *packet) {
  this->repeater_control_(packet);
  if (packet->payload_len + 4 > sizeof(this->out_) || !this->app_connected_())
    return;
  int i = 0;
  this->out_[i++] = PUSH_CODE_CONTROL_DATA;
  this->out_[i++] = (int8_t) (this->_radio->getLastSNR() * 4);
  this->out_[i++] = (int8_t) this->_radio->getLastRSSI();
  this->out_[i++] = packet->path_len;
  memcpy(&this->out_[i], packet->payload, packet->payload_len);
  i += packet->payload_len;
  this->write_(this->out_, i);
}

void EsphomeMesh::logRxRaw(float snr, float rssi, const uint8_t raw[], int len) {
  if (!this->app_connected_() || len + 3 > MAX_FRAME_SIZE)
    return;
  int i = 0;
  this->out_[i++] = PUSH_CODE_LOG_RX_DATA;
  this->out_[i++] = (int8_t) (snr * 4);
  this->out_[i++] = (int8_t) rssi;
  memcpy(&this->out_[i], raw, len);
  i += len;
  this->write_(this->out_, i);
}

// as MeshCore's chat examples
uint32_t EsphomeMesh::calcFloodTimeoutMillisFor(uint32_t pkt_airtime_millis) const {
  return 500 + 16.0f * pkt_airtime_millis;
}

uint32_t EsphomeMesh::calcDirectTimeoutMillisFor(uint32_t pkt_airtime_millis, uint8_t path_len) const {
  return 500 + (pkt_airtime_millis * 6.0f + 250) * ((path_len & 63) + 1);
}

void EsphomeMesh::onSendTimeout() { ESP_LOGD(TAG, "Send timeout"); }

// Telemetry request from a contact (e.g. a "tracked client" in Home Assistant), as the companion:
// battery always when allowed, position when the location permission allows it. Cayenne LPP, channel 1.
uint8_t EsphomeMesh::onContactRequest(const ContactInfo &contact, uint32_t sender_timestamp, const uint8_t *data,
                                      uint8_t len, uint8_t *reply) {
  if (len < 2 || data[0] != REQ_TYPE_GET_TELEMETRY_DATA)
    return 0;
  auto allowed = [&](uint8_t mode, uint8_t perm) -> uint8_t {
    if (mode == 2)
      return perm;  // all
    if (mode == 1)
      return (contact.flags >> 1) & perm;  // per-contact flags (favourites)
    return 0;
  };
  uint8_t perms = allowed(this->telemetry_modes_ & 3, TELEM_PERM_BASE) |
                  allowed((this->telemetry_modes_ >> 2) & 3, 0x02 /* location */) |
                  allowed((this->telemetry_modes_ >> 4) & 3, 0x04 /* environment */);
  perms &= ~data[1];  // the requester's inverse mask
  if ((perms & TELEM_PERM_BASE) == 0) {
    ESP_LOGD(TAG, "Telemetry request from '%s' not allowed", contact.name);
    return 0;
  }
  MeshCoreComponent *p = this->parent_;
  memcpy(reply, &sender_timestamp, 4);  // reflected as a tag
  bool loc = perms & 0x02, env = perms & 0x04;
  size_t n = p->build_telemetry(&reply[4], TELEMETRY_MAX, loc, env);
  ESP_LOGI(TAG, "Telemetry for '%s'%s%s", contact.name, loc && p->has_position() ? " with position" : "",
           env ? " with sensors" : "");
  return 4 + n;
}

// ---------------------------------------------------------------- app commands

void EsphomeMesh::companion_loop() {
  // the contact list goes out one contact per loop, like upstream
  if (!this->iter_started_ || !this->app_connected_() || this->app_busy_())
    return;
  ContactInfo c;
  if (this->iter_.hasNext(this, c)) {
    if (c.lastmod > this->iter_since_) {
      this->write_contact_(RESP_CODE_CONTACT, c);
      this->iter_most_recent_ = std::max(this->iter_most_recent_, c.lastmod);
    }
  } else {
    this->out_[0] = RESP_CODE_END_OF_CONTACTS;
    memcpy(&this->out_[1], &this->iter_most_recent_, 4);
    this->write_(this->out_, 5);
    this->iter_started_ = false;
  }
}

// Text commands of the companion CLI that the apps use (CMD_RUN_CLI_COMMAND). Settings that
// live in YAML are read-only here.
void EsphomeMesh::handle_cli_(const char *cmd, char *reply, size_t size) {
  MeshCoreComponent *p = this->parent_;
  while (*cmd == ' ')
    cmd++;
  if (strlen(cmd) > 4 && cmd[2] == '|' && size > 4) {  // optional "NN|" prefix, reflected in the reply
    memcpy(reply, cmd, 3);
    reply += 3;
    size -= 3;
    cmd += 3;
  }
  if (strcmp(cmd, "ver") == 0) {
    snprintf(reply, size, "%s (Build: %s)", FIRMWARE_VERSION, FIRMWARE_BUILD_DATE);
  } else if (strcmp(cmd, "board") == 0) {
    snprintf(reply, size, "ESPHome");
  } else if (strcmp(cmd, "get name") == 0) {
    snprintf(reply, size, "> %s", p->node_name().c_str());
  } else if (strcmp(cmd, "reboot") == 0) {
    snprintf(reply, size, "OK - rebooting");
    App.safe_reboot();
  } else if (strcmp(cmd, "get wifi.status") == 0) {
#ifdef USE_WIFI
    bool on = wifi::global_wifi_component != nullptr && wifi::global_wifi_component->is_connected();
    snprintf(reply, size, "> %s", on ? "connected" : "disconnected");
#else
    snprintf(reply, size, "> %s", network::is_connected() ? "connected (ethernet)" : "disconnected");
#endif
  } else if (strcmp(cmd, "get wifi.enabled") == 0) {
#ifdef USE_WIFI
    snprintf(reply, size, "> %d", p->wifi_enabled() ? 1 : 0);
#else
    snprintf(reply, size, "> 0");
#endif
  } else if (strncmp(cmd, "set wifi.enabled ", 17) == 0) {
#ifdef USE_WIFI
    bool on = cmd[17] == '1';
    p->set_wifi_enabled(on);
    snprintf(reply, size, "> wifi.enabled is now %d (applied now, kept across reboots)", on ? 1 : 0);
#else
    snprintf(reply, size, "Error, no wifi: in YAML");
#endif
  } else if (strcmp(cmd, "get wifi.ssid") == 0) {
#ifdef USE_WIFI
    char ssid[wifi::SSID_BUFFER_SIZE];
    const char *s = wifi::global_wifi_component != nullptr
                        ? wifi::global_wifi_component->wifi_ssid_to(std::span<char, wifi::SSID_BUFFER_SIZE>(ssid))
                        : "";
    snprintf(reply, size, "> %s", s[0] ? s : "(not set)");
#else
    snprintf(reply, size, "> (not set)");
#endif
  } else if (strcmp(cmd, "get wifi.rssi") == 0) {
#ifdef USE_WIFI
    int rssi = wifi::global_wifi_component != nullptr ? wifi::global_wifi_component->wifi_rssi() : 0;
    snprintf(reply, size, "> %d dBm", rssi);
#else
    snprintf(reply, size, "> (no wifi)");
#endif
  } else if (strcmp(cmd, "get wifi.ip") == 0 || strcmp(cmd, "get ip") == 0) {
    char ip[network::IP_ADDRESS_BUFFER_SIZE] = "";
    for (auto &a : network::get_ip_addresses()) {
      if (a.is_set() && a.is_ip4()) {
        a.str_to(ip);
        break;
      }
    }
    snprintf(reply, size, "> %s", ip[0] ? ip : "(not connected)");
  } else if (strcmp(cmd, "get wifi.pwd") == 0) {
    snprintf(reply, size, "> (hidden; set in YAML)");
  } else if (strncmp(cmd, "set wifi.", 9) == 0 || strncmp(cmd, "set name ", 9) == 0 ||
             strncmp(cmd, "set pin ", 8) == 0 || strncmp(cmd, "set tz.offset ", 14) == 0 ||
             strncmp(cmd, "set ble.name", 12) == 0) {
    snprintf(reply, size, "Error, configured in ESPHome YAML");
  } else if (strcmp(cmd, "get ble.name") == 0) {
#ifdef USE_MESHCORE_BLE
    snprintf(reply, size, "> %s", p->ble_name().c_str());
#else
    snprintf(reply, size, "> (no ble)");
#endif
  } else if (strncmp(cmd, "set adc.multiplier ", 19) == 0 || strcmp(cmd, "get adc.multiplier") == 0) {
    snprintf(reply, size, "Error: unsupported");  // the battery_voltage sensor is calibrated in YAML
  } else if (strcmp(cmd, "get tz.offset") == 0) {
    snprintf(reply, size, "> 0");
  } else if (strcmp(cmd, "get radio") == 0) {
    const EsphomeRadio &r = p->radio();
    snprintf(reply, size, "> %.3f,%.1f,%u,%u", p->freq_hz() / 1e6, r.bandwidth_hz() / 1000.0,
             r.spreading_factor(), r.coding_rate());
  } else if (strcmp(cmd, "get tx") == 0) {
    snprintf(reply, size, "> %d", p->tx_power());
  } else if (strcmp(cmd, "get bat") == 0 || strcmp(cmd, "get battery") == 0) {
    snprintf(reply, size, "> %u mV", p->battery_millivolts());
  } else if (strcmp(cmd, "uptime") == 0) {
    snprintf(reply, size, "> %lu s", (unsigned long) (this->_ms->getMillis() / 1000));
  } else {
    snprintf(reply, size, "Unknown command");
  }
  ESP_LOGD(TAG, "CLI '%s' -> %s", cmd, reply);
}

void EsphomeMesh::handle_frame(uint8_t *f, size_t len) {
  MeshCoreComponent *p = this->parent_;
  uint8_t cmd = f[0];
  ESP_LOGV(TAG, "App command %u (%u bytes)", cmd, (unsigned) len);

  if (cmd == CMD_DEVICE_QUERY && len >= 2) {
    this->app_ver_ = f[1];
    int i = 0;
    this->out_[i++] = RESP_CODE_DEVICE_INFO;
    this->out_[i++] = FIRMWARE_VER_CODE;
    this->out_[i++] = MAX_CONTACTS / 2;
    this->out_[i++] = MAX_GROUP_CHANNELS;
    memcpy(&this->out_[i], &this->ble_pin_, 4);
    i += 4;
    memset(&this->out_[i], 0, 12);
    memcpy(&this->out_[i], FIRMWARE_BUILD_DATE, std::min<size_t>(strlen(FIRMWARE_BUILD_DATE), 11));
    i += 12;
    memset(&this->out_[i], 0, 40);
    strncpy((char *) &this->out_[i], "ESPHome", 39);
    i += 40;
    memset(&this->out_[i], 0, 20);
    strncpy((char *) &this->out_[i], FIRMWARE_VERSION, 19);
    i += 20;
    this->out_[i++] = p->forwards() ? 1 : 0;
    this->out_[i++] = p->path_hash_size() - 1;  // path hash mode
    this->write_(this->out_, i);
    ESP_LOGI(TAG, "App connected (protocol v%u)", this->app_ver_);
  } else if (cmd == CMD_APP_START && len >= 8) {
    f[len] = 0;
    ESP_LOGI(TAG, "App '%s' started", (const char *) &f[8]);
    this->iter_started_ = false;
    int i = 0;
    this->out_[i++] = RESP_CODE_SELF_INFO;
    this->out_[i++] = p->role() == ROLE_REPEATER ? ADV_TYPE_REPEATER : ADV_TYPE_CHAT;
    this->out_[i++] = p->tx_power();
    this->out_[i++] = MAX_LORA_TX_POWER;
    memcpy(&this->out_[i], this->self_id.pub_key, PUB_KEY_SIZE);
    i += PUB_KEY_SIZE;
    int32_t lat = p->has_position() ? (int32_t) (p->latitude() * 1e6) : 0;
    int32_t lon = p->has_position() ? (int32_t) (p->longitude() * 1e6) : 0;
    memcpy(&this->out_[i], &lat, 4);
    i += 4;
    memcpy(&this->out_[i], &lon, 4);
    i += 4;
    this->out_[i++] = this->multi_acks_;
    this->out_[i++] = p->advert_loc_policy();
    this->out_[i++] = this->telemetry_modes_;
    this->out_[i++] = this->manual_add_contacts_;
    const EsphomeRadio &r = p->radio();
    uint32_t freq = p->freq_hz() / 1000, bw = r.bandwidth_hz();
    memcpy(&this->out_[i], &freq, 4);
    i += 4;
    memcpy(&this->out_[i], &bw, 4);
    i += 4;
    this->out_[i++] = r.spreading_factor();
    this->out_[i++] = r.coding_rate();
    size_t nlen = std::min<size_t>(p->node_name().size(), MAX_FRAME_SIZE - i);
    memcpy(&this->out_[i], p->node_name().data(), nlen);
    i += nlen;
    this->write_(this->out_, i);
  } else if (cmd == CMD_SEND_TXT_MSG && len >= 14) {
    size_t i = 1;
    uint8_t txt_type = f[i++];
    uint8_t attempt = f[i++];
    uint32_t ts;
    memcpy(&ts, &f[i], 4);
    i += 4;
    ContactInfo *to = this->lookupContactByPubKey(&f[i], 6);
    i += 6;
    if (to == nullptr || (txt_type != TXT_TYPE_PLAIN && txt_type != TXT_TYPE_CLI_DATA &&
                          txt_type != TXT_TYPE_CLI_COMMAND)) {
      this->write_err_(to == nullptr ? ERR_CODE_NOT_FOUND : ERR_CODE_UNSUPPORTED_CMD);
      return;
    }
    f[len] = 0;
    const char *text = (const char *) &f[i];
    uint32_t est_timeout, ack = 0;
    int result;
    if (txt_type == TXT_TYPE_PLAIN) {
      result = this->sendMessage(*to, ts, attempt, text, ack, est_timeout);
    } else {
      ts = this->getRTCClock()->getCurrentTimeUnique();
      result = this->sendCommandData(*to, ts, attempt, txt_type, text, est_timeout);
    }
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->track_ack(ack, to);
      this->write_sent_(result, ack, est_timeout);
      ESP_LOGI(TAG, "App -> '%s': %s", to->name, text);
    }
  } else if (cmd == CMD_SEND_CHANNEL_TXT_MSG && len >= 7) {
    uint8_t txt_type = f[1], idx = f[2];
    uint32_t ts;
    memcpy(&ts, &f[3], 4);
    ChannelDetails ch;
    if (txt_type != TXT_TYPE_PLAIN) {
      this->write_err_(ERR_CODE_UNSUPPORTED_CMD);
    } else if (this->getChannel(idx, ch) && ch.name[0] != 0 &&
               this->sendGroupMessage(ts, ch.channel, p->node_name().c_str(), (const char *) &f[7], len - 7)) {
      ESP_LOGI(TAG, "App -> [%s]: %.*s", ch.name, (int) (len - 7), (const char *) &f[7]);
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_SEND_CHANNEL_DATA && len >= 4) {
    size_t i = 1;
    uint8_t idx = f[i++];
    uint8_t path_len = f[i++];
    if (!mesh::Packet::isValidPathLen(path_len) && path_len != OUT_PATH_UNKNOWN) {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
      return;
    }
    uint8_t path[MAX_PATH_SIZE];
    if (path_len != OUT_PATH_UNKNOWN)
      i += mesh::Packet::writePath(path, &f[i], path_len);
    if (i + 2 > len) {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
      return;
    }
    uint16_t data_type = f[i] | (f[i + 1] << 8);
    i += 2;
    int plen = len - i;
    ChannelDetails ch;
    if (!this->getChannel(idx, ch) || ch.name[0] == 0) {
      this->write_err_(ERR_CODE_NOT_FOUND);
    } else if (data_type == DATA_TYPE_RESERVED || plen > MAX_GROUP_DATA_LENGTH) {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    } else if (this->sendGroupData(ch.channel, path, path_len, data_type, &f[i], plen)) {
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_TABLE_FULL);
    }
  } else if (cmd == CMD_GET_CONTACTS) {
    if (this->iter_started_) {
      this->write_err_(ERR_CODE_BAD_STATE);
      return;
    }
    this->iter_since_ = 0;
    if (len >= 5)
      memcpy(&this->iter_since_, &f[1], 4);
    this->out_[0] = RESP_CODE_CONTACTS_START;
    uint32_t count = this->getNumContacts();
    memcpy(&this->out_[1], &count, 4);
    this->write_(this->out_, 5);
    this->iter_ = this->startContactsIterator();
    this->iter_started_ = true;
    this->iter_most_recent_ = 0;
  } else if (cmd == CMD_SET_ADVERT_NAME && len >= 2) {
    p->set_node_name_runtime(std::string((const char *) &f[1], std::min<size_t>(len - 1, 31)));
    ESP_LOGW(TAG, "App set the name to '%s' (until reboot; set 'name' in YAML to keep it)", p->node_name().c_str());
    this->write_ok_();
  } else if (cmd == CMD_SET_ADVERT_LATLON && len >= 9) {
    int32_t lat, lon;
    memcpy(&lat, &f[1], 4);
    memcpy(&lon, &f[5], 4);
    if (lat > 90e6 || lat < -90e6 || lon > 180e6 || lon < -180e6) {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    } else {
      p->set_app_position(lat, lon);
      this->write_ok_();
    }
  } else if (cmd == CMD_GET_DEVICE_TIME) {
    this->out_[0] = RESP_CODE_CURR_TIME;
    uint32_t now = this->getRTCClock()->getCurrentTime();
    memcpy(&this->out_[1], &now, 4);
    this->write_(this->out_, 5);
  } else if (cmd == CMD_SET_DEVICE_TIME && len >= 5) {
    uint32_t secs;
    memcpy(&secs, &f[1], 4);
    if (secs >= this->getRTCClock()->getCurrentTime()) {
      this->getRTCClock()->setCurrentTime(secs);
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    }
  } else if (cmd == CMD_SEND_SELF_ADVERT) {
    p->send_advert(len >= 2 && f[1] == 1);
    this->write_ok_();
  } else if (cmd == CMD_RESET_PATH && len >= 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c != nullptr) {
      c->out_path_len = OUT_PATH_UNKNOWN;
      p->contacts_changed();
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_ADD_UPDATE_CONTACT && len >= 1 + 32 + 2 + 1) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    uint32_t last_mod = this->getRTCClock()->getCurrentTime();
    if (c != nullptr) {
      this->update_contact_from_frame_(*c, last_mod, f, len);
      c->lastmod = last_mod;
      p->contacts_changed();
      this->write_ok_();
    } else {
      ContactInfo nc;
      memset(&nc, 0, sizeof(nc));
      this->update_contact_from_frame_(nc, last_mod, f, len);
      nc.lastmod = last_mod;
      if (this->addContact(nc)) {
        p->contacts_changed();
        this->write_ok_();
      } else {
        this->write_err_(ERR_CODE_TABLE_FULL);
      }
    }
  } else if (cmd == CMD_REMOVE_CONTACT && len >= 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c != nullptr && this->removeContact(*c)) {
      p->contacts_changed();
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_SHARE_CONTACT && len >= 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c == nullptr) {
      this->write_err_(ERR_CODE_NOT_FOUND);
    } else if (this->shareContactZeroHop(*c)) {
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_TABLE_FULL);
    }
  } else if (cmd == CMD_GET_CONTACT_BY_KEY && len >= 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c != nullptr) {
      this->write_contact_(RESP_CODE_CONTACT, *c);
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_EXPORT_CONTACT) {
    if (len < 1 + PUB_KEY_SIZE) {  // our own card
      uint8_t type = p->role() == ROLE_REPEATER ? ADV_TYPE_REPEATER : ADV_TYPE_CHAT;
      mesh::Packet *pkt = this->create_advert(type, p->node_name().c_str(),
                                              p->has_position() && p->advert_loc_policy() != 0, p->latitude(),
                                              p->longitude());
      if (pkt == nullptr) {
        this->write_err_(ERR_CODE_TABLE_FULL);
        return;
      }
      pkt->header |= ROUTE_TYPE_FLOOD;
      this->out_[0] = RESP_CODE_EXPORT_CONTACT;
      uint8_t n = pkt->writeTo(&this->out_[1]);
      this->releasePacket(pkt);
      this->write_(this->out_, n + 1);
    } else {
      ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
      uint8_t n;
      if (c != nullptr && (n = this->exportContact(*c, &this->out_[1])) > 0) {
        this->out_[0] = RESP_CODE_EXPORT_CONTACT;
        this->write_(this->out_, n + 1);
      } else {
        this->write_err_(ERR_CODE_NOT_FOUND);
      }
    }
  } else if (cmd == CMD_IMPORT_CONTACT && len > 2 + 32 + 64) {
    if (this->importContact(&f[1], len - 1)) {
      p->contacts_changed();
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    }
  } else if (cmd == CMD_SYNC_NEXT_MESSAGE) {
    if (!this->offline_q_.empty()) {
      QueuedFrame qf = this->offline_q_.front();
      this->offline_q_.pop_front();
      this->write_(qf.buf, qf.len);
    } else {
      uint8_t b = RESP_CODE_NO_MORE_MESSAGES;
      this->write_(&b, 1);
    }
  } else if (cmd == CMD_SET_RADIO_PARAMS && len >= 11) {
    // a client takes the radio and client repeat from the app (kept in NVS), as upstream; a repeater keeps
    // its YAML radio and accepts only what it already runs
    uint32_t freq, bw;
    memcpy(&freq, &f[1], 4);
    memcpy(&bw, &f[5], 4);
    bool repeat = len >= 12 && f[11] != 0;
    const EsphomeRadio &r = p->radio();
    bool same = freq == p->freq_hz() / 1000 && bw == r.bandwidth_hz() && f[9] == r.spreading_factor() &&
                f[10] == r.coding_rate();
    if (p->role() != ROLE_REPEATER) {
      if (p->set_app_radio(freq, bw, f[9], f[10], repeat)) {
        this->write_ok_();
      } else {
        ESP_LOGW(TAG, "App radio %" PRIu32 " kHz / %" PRIu32 " Hz / SF%u / CR%u%s refused", freq, bw, f[9], f[10],
                 repeat ? " with client repeat" : "");
        this->write_err_(ERR_CODE_ILLEGAL_ARG);
      }
    } else if (same) {
      this->write_ok_();
    } else {
      ESP_LOGW(TAG, "App asked for radio %" PRIu32 " kHz / %" PRIu32 " Hz / SF%u / CR%u: set it in the sx126x YAML",
               freq, bw, f[9], f[10]);
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    }
  } else if (cmd == CMD_SET_RADIO_TX_POWER && len >= 2) {
    if ((int8_t) f[1] == p->tx_power()) {
      this->write_ok_();
    } else {
      ESP_LOGW(TAG, "App asked for %d dBm: set pa_power in the sx126x YAML", (int8_t) f[1]);
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    }
  } else if (cmd == CMD_SET_TUNING_PARAMS && len >= 9) {
    uint32_t rx, af;
    memcpy(&rx, &f[1], 4);
    memcpy(&af, &f[5], 4);
    this->rx_delay_base_ = rx / 1000.0f;
    p->set_airtime_factor_runtime(af / 1000.0f);
    this->write_ok_();
  } else if (cmd == CMD_GET_TUNING_PARAMS) {
    uint32_t rx = this->rx_delay_base_ * 1000, af = p->airtime_factor() * 1000;
    this->out_[0] = RESP_CODE_TUNING_PARAMS;
    memcpy(&this->out_[1], &rx, 4);
    memcpy(&this->out_[5], &af, 4);
    this->write_(this->out_, 9);
  } else if (cmd == CMD_SET_OTHER_PARAMS && len >= 2) {
    this->manual_add_contacts_ = f[1];
    if (len >= 3)
      p->set_app_telemetry_modes(f[2]);
    if (len >= 4)
      p->set_advert_loc_policy(f[3]);
    if (len >= 5)
      this->multi_acks_ = f[4];
    this->write_ok_();
  } else if (cmd == CMD_SET_PATH_HASH_MODE && len >= 3 && f[1] == 0) {
    if (f[2] >= 3) {  // mode 3 is reserved upstream
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    } else {
      p->set_app_path_hash_size(f[2] + 1);
      this->write_ok_();
    }
  } else if (cmd == CMD_REBOOT && len >= 7 && memcmp(&f[1], "reboot", 6) == 0) {
    ESP_LOGI(TAG, "Reboot requested by the app");
    App.safe_reboot();
  } else if (cmd == CMD_GET_BATT_AND_STORAGE) {
    uint16_t mv = p->battery_millivolts();
    uint32_t used = (this->getNumContacts() * 160 + 1023) / 1024, total = (MAX_CONTACTS * 160 + 1023) / 1024;
    this->out_[0] = RESP_CODE_BATT_AND_STORAGE;
    memcpy(&this->out_[1], &mv, 2);
    memcpy(&this->out_[3], &used, 4);
    memcpy(&this->out_[7], &total, 4);
    this->write_(this->out_, 11);
  } else if (cmd == CMD_EXPORT_PRIVATE_KEY && p->private_key_export()) {
    // YAML private_key_export, as upstream's ENABLE_PRIVATE_KEY_EXPORT (e.g. MQTT auth tokens)
    this->out_[0] = RESP_CODE_PRIVATE_KEY;
    this->self_id.writeTo(&this->out_[1], 64);
    this->write_(this->out_, 65);
    ESP_LOGW(TAG, "Private key exported to the app");
  } else if (cmd == CMD_EXPORT_PRIVATE_KEY || cmd == CMD_IMPORT_PRIVATE_KEY) {
    uint8_t b = RESP_CODE_DISABLED;  // the identity comes from YAML or NVS
    this->write_(&b, 1);
  } else if (cmd == CMD_SEND_RAW_DATA && len >= 6) {
    size_t i = 1;
    uint8_t path_len = f[i++];
    if (!mesh::Packet::isValidPathLen(path_len)) {
      this->write_err_(ERR_CODE_UNSUPPORTED_CMD);
      return;
    }
    uint8_t path[MAX_PATH_SIZE];
    i += mesh::Packet::writePath(path, &f[i], path_len);
    if (i + 4 > len) {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
      return;
    }
    mesh::Packet *pkt = this->createRawData(&f[i], len - i);
    if (pkt != nullptr) {
      this->sendDirect(pkt, path, path_len);
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_TABLE_FULL);
    }
  } else if (cmd == CMD_SEND_LOGIN && len >= 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c == nullptr) {
      this->write_err_(ERR_CODE_NOT_FOUND);
      return;
    }
    f[len] = 0;
    uint32_t est_timeout;
    int result = this->sendLogin(*c, (const char *) &f[1 + PUB_KEY_SIZE], est_timeout);
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->clear_pending_();
      memcpy(&this->pending_login_, c->id.pub_key, 4);
      this->write_sent_(result, this->pending_login_, est_timeout);
    }
  } else if (cmd == CMD_SEND_ANON_REQ && len > 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    ContactInfo anon;
    if (c == nullptr) {  // requests to nodes not in contacts are allowed
      memset(&anon, 0, sizeof(anon));
      memcpy(anon.id.pub_key, &f[1], PUB_KEY_SIZE);
      anon.out_path_len = 0;
      anon.type = ADV_TYPE_NONE;
      anon.lastmod = this->getRTCClock()->getCurrentTime();
      if (this->addContact(anon))
        c = &anon;
    }
    if (c == nullptr) {
      this->write_err_(ERR_CODE_TABLE_FULL);
      return;
    }
    uint32_t tag, est_timeout;
    int result = this->sendAnonReq(*c, &f[1 + PUB_KEY_SIZE], len - (1 + PUB_KEY_SIZE), tag, est_timeout);
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->clear_pending_();
      this->pending_req_ = tag;
      this->write_sent_(result, tag, est_timeout);
    }
  } else if (cmd == CMD_SEND_STATUS_REQ && len >= 1 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c == nullptr) {
      this->write_err_(ERR_CODE_NOT_FOUND);
      return;
    }
    uint32_t tag, est_timeout;
    int result = this->sendRequest(*c, REQ_TYPE_GET_STATUS, tag, est_timeout);
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->clear_pending_();
      memcpy(&this->pending_status_, c->id.pub_key, 4);
      this->write_sent_(result, tag, est_timeout);
    }
  } else if (cmd == CMD_SEND_PATH_DISCOVERY_REQ && len >= 2 + PUB_KEY_SIZE && f[1] == 0) {
    ContactInfo *c = this->lookupContactByPubKey(&f[2], PUB_KEY_SIZE);
    if (c == nullptr) {
      this->write_err_(ERR_CODE_NOT_FOUND);
      return;
    }
    uint8_t req[9];
    req[0] = REQ_TYPE_GET_TELEMETRY_DATA;
    req[1] = ~TELEM_PERM_BASE;
    memset(&req[2], 0, 3);
    this->getRNG()->random(&req[5], 4);
    uint8_t save = c->out_path_len;
    c->out_path_len = OUT_PATH_UNKNOWN;  // a path discovery is a flooded request
    uint32_t tag, est_timeout;
    int result = this->sendRequest(*c, req, sizeof(req), tag, est_timeout);
    c->out_path_len = save;
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->clear_pending_();
      this->pending_discovery_ = tag;
      this->write_sent_(result, tag, est_timeout);
    }
  } else if (cmd == CMD_SEND_TELEMETRY_REQ && len >= 4 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[4], PUB_KEY_SIZE);
    if (c == nullptr) {
      this->write_err_(ERR_CODE_NOT_FOUND);
      return;
    }
    uint32_t tag, est_timeout;
    int result = this->sendRequest(*c, REQ_TYPE_GET_TELEMETRY_DATA, tag, est_timeout);
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->clear_pending_();
      this->pending_telemetry_ = tag;
      this->write_sent_(result, tag, est_timeout);
    }
  } else if (cmd == CMD_SEND_TELEMETRY_REQ && len == 4) {
    // own telemetry, Cayenne LPP: channel 1 (self) voltage in 0.01 V, as upstream
    int i = 0;
    this->out_[i++] = PUSH_CODE_TELEMETRY_RESPONSE;
    this->out_[i++] = 0;
    memcpy(&this->out_[i], this->self_id.pub_key, 6);
    i += 6;
    i += p->build_telemetry(&this->out_[i], TELEMETRY_MAX, true, true);  // all of it, as upstream
    this->write_(this->out_, i);
  } else if (cmd == CMD_SEND_BINARY_REQ && len >= 2 + PUB_KEY_SIZE) {
    ContactInfo *c = this->lookupContactByPubKey(&f[1], PUB_KEY_SIZE);
    if (c == nullptr) {
      this->write_err_(ERR_CODE_NOT_FOUND);
      return;
    }
    uint32_t tag, est_timeout;
    int result = this->sendRequest(*c, &f[1 + PUB_KEY_SIZE], len - (1 + PUB_KEY_SIZE), tag, est_timeout);
    if (result == MSG_SEND_FAILED) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else {
      this->clear_pending_();
      this->pending_req_ = tag;
      this->write_sent_(result, tag, est_timeout);
    }
  } else if (cmd == CMD_HAS_CONNECTION && len >= 1 + PUB_KEY_SIZE) {
    if (this->hasConnectionTo(&f[1])) {
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_LOGOUT && len >= 1 + PUB_KEY_SIZE) {
    this->stopConnection(&f[1]);
    this->write_ok_();
  } else if (cmd == CMD_GET_CHANNEL && len >= 2) {
    ChannelDetails ch;
    if (this->getChannel(f[1], ch)) {
      int i = 0;
      this->out_[i++] = RESP_CODE_CHANNEL_INFO;
      this->out_[i++] = f[1];
      memset(&this->out_[i], 0, 32);
      strncpy((char *) &this->out_[i], ch.name, 31);
      i += 32;
      memcpy(&this->out_[i], ch.channel.secret, 16);
      i += 16;
      this->write_(this->out_, i);
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_SET_CHANNEL && len >= 2 + 32 + 32) {
    this->write_err_(ERR_CODE_UNSUPPORTED_CMD);  // 256-bit keys: not in the protocol yet
  } else if (cmd == CMD_SET_CHANNEL && len >= 2 + 32 + 16) {
    uint8_t idx = f[1];
    if (idx < p->yaml_channel_count()) {
      ESP_LOGW(TAG, "App tried to change channel %u, which is set in YAML", idx);
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
      return;
    }
    ChannelDetails ch;
    memset(&ch, 0, sizeof(ch));
    memcpy(ch.name, &f[2], 31);
    memcpy(ch.channel.secret, &f[2 + 32], 16);
    if (this->setChannel(idx, ch)) {
      if (ch.name[0] != 0)
        ESP_LOGI(TAG, "App set channel %u to '%s'", idx, ch.name);
      else
        ESP_LOGI(TAG, "App removed channel %u", idx);
      p->channels_changed();
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_NOT_FOUND);
    }
  } else if (cmd == CMD_SIGN_START) {
    this->out_[0] = RESP_CODE_SIGN_START;
    this->out_[1] = 0;
    uint32_t max = MAX_SIGN_DATA_LEN;
    memcpy(&this->out_[2], &max, 4);
    this->write_(this->out_, 6);
    this->sign_data_.clear();
    this->signing_ = true;
  } else if (cmd == CMD_SIGN_DATA && len > 1) {
    if (!this->signing_ || this->sign_data_.size() + (len - 1) > MAX_SIGN_DATA_LEN) {
      this->write_err_(this->signing_ ? ERR_CODE_TABLE_FULL : ERR_CODE_BAD_STATE);
    } else {
      this->sign_data_.insert(this->sign_data_.end(), &f[1], &f[len]);
      this->write_ok_();
    }
  } else if (cmd == CMD_SIGN_FINISH) {
    if (!this->signing_) {
      this->write_err_(ERR_CODE_BAD_STATE);
      return;
    }
    this->self_id.sign(&this->out_[1], this->sign_data_.data(), this->sign_data_.size());
    this->sign_data_.clear();
    this->sign_data_.shrink_to_fit();
    this->signing_ = false;
    this->out_[0] = RESP_CODE_SIGNATURE;
    this->write_(this->out_, 1 + SIGNATURE_SIZE);
  } else if (cmd == CMD_SEND_TRACE_PATH && len > 10 && len - 10 < MAX_PACKET_PAYLOAD - 5) {
    uint8_t path_len = len - 10;
    uint8_t flags = f[9];
    uint8_t path_sz = flags & 0x03;
    if ((path_len >> path_sz) > MAX_PATH_SIZE || (path_len % (1 << path_sz)) != 0) {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
      return;
    }
    uint32_t tag, auth;
    memcpy(&tag, &f[1], 4);
    memcpy(&auth, &f[5], 4);
    mesh::Packet *pkt = this->createTrace(tag, auth, flags);
    if (pkt == nullptr) {
      this->write_err_(ERR_CODE_TABLE_FULL);
      return;
    }
    this->sendDirect(pkt, &f[10], path_len);
    uint32_t t = this->_radio->getEstAirtimeFor(pkt->payload_len + pkt->path_len + 2);
    uint32_t est_timeout = this->calcDirectTimeoutMillisFor(t, path_len >> path_sz);
    this->write_sent_(MSG_SEND_SENT_DIRECT, tag, est_timeout);
  } else if (cmd == CMD_SET_DEVICE_PIN && len >= 5) {
    uint32_t pin;
    memcpy(&pin, &f[1], 4);
    if (pin == 0 || (pin >= 100000 && pin <= 999999)) {
      this->ble_pin_ = pin;
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    }
  } else if (cmd == CMD_GET_CUSTOM_VARS) {
    uint8_t b = RESP_CODE_CUSTOM_VARS;  // no sensors with settings
    this->write_(&b, 1);
  } else if (cmd == CMD_SET_CUSTOM_VAR) {
    this->write_err_(ERR_CODE_ILLEGAL_ARG);
  } else if (cmd == CMD_GET_ADVERT_PATH && len >= PUB_KEY_SIZE + 2) {
    for (auto &ap : this->advert_paths_) {
      if (ap.recv_timestamp != 0 && memcmp(ap.prefix, &f[2], sizeof(ap.prefix)) == 0) {
        int i = 0;
        this->out_[i++] = RESP_CODE_ADVERT_PATH;
        memcpy(&this->out_[i], &ap.recv_timestamp, 4);
        i += 4;
        this->out_[i++] = ap.path_len;
        i += mesh::Packet::writePath(&this->out_[i], ap.path, ap.path_len);
        this->write_(this->out_, i);
        return;
      }
    }
    this->write_err_(ERR_CODE_NOT_FOUND);
  } else if (cmd == CMD_GET_STATS && len >= 2) {
    int i = 0;
    this->out_[i++] = RESP_CODE_STATS;
    this->out_[i++] = f[1];
    if (f[1] == STATS_TYPE_CORE) {
      uint16_t mv = p->battery_millivolts();
      uint32_t uptime = this->_ms->getMillis() / 1000;
      memcpy(&this->out_[i], &mv, 2);
      i += 2;
      memcpy(&this->out_[i], &uptime, 4);
      i += 4;
      memcpy(&this->out_[i], &this->_err_flags, 2);
      i += 2;
      this->out_[i++] = (uint8_t) this->_mgr->getOutboundTotal();
    } else if (f[1] == STATS_TYPE_RADIO) {
      int16_t noise = (int16_t) this->_radio->getNoiseFloor();
      uint32_t tx = this->getTotalAirTime() / 1000, rx = this->getReceiveAirTime() / 1000;
      memcpy(&this->out_[i], &noise, 2);
      i += 2;
      this->out_[i++] = (int8_t) this->_radio->getLastRSSI();
      this->out_[i++] = (int8_t) (this->_radio->getLastSNR() * 4);
      memcpy(&this->out_[i], &tx, 4);
      i += 4;
      memcpy(&this->out_[i], &rx, 4);
      i += 4;
    } else if (f[1] == STATS_TYPE_PACKETS) {
      uint32_t v[7] = {p->radio().rx_count(), p->radio().tx_count(), this->getNumSentFlood(),
                       this->getNumSentDirect(), this->getNumRecvFlood(), this->getNumRecvDirect(), p->radio().recv_errors()};
      memcpy(&this->out_[i], v, sizeof(v));
      i += sizeof(v);
    } else {
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
      return;
    }
    this->write_(this->out_, i);
  } else if (cmd == CMD_FACTORY_RESET && len >= 6 && memcmp(&f[1], "reset", 5) == 0) {
    ESP_LOGW(TAG, "Factory reset requested by the app: clearing contacts");
    p->reset_contacts_storage();
    this->write_ok_();
    App.safe_reboot();
  } else if (cmd == CMD_SET_FLOOD_SCOPE_KEY && len >= 2 && f[1] == 0) {
    // scope override for the app's floods (16-byte key), or back to the default scope
    if (len >= 2 + 16) {
      memcpy(this->send_scope_.key, &f[2], 16);
    } else {
      memset(this->send_scope_.key, 0, 16);
    }
    this->send_unscoped_ = false;
    ESP_LOGI(TAG, "App flood scope: %s", this->send_scope_.is_null() ? "default" : "set");
    this->write_ok_();
  } else if (cmd == CMD_SET_FLOOD_SCOPE_KEY && len >= 2 && f[1] == 1) {
    this->send_unscoped_ = true;  // the app asks for unscoped floods
    ESP_LOGI(TAG, "App flood scope: none (unscoped)");
    this->write_ok_();
  } else if (cmd == CMD_SET_DEFAULT_FLOOD_SCOPE && len >= 1) {
    if (len >= 1 + 31 + 16) {
      size_t n = strnlen((const char *) &f[1], 31);
      if (n > 0 && n < 31) {
        const char *name = (const char *) &f[1];
        p->set_app_default_scope(std::string(name[0] == '#' ? name + 1 : name), &f[1 + 31]);
        this->write_ok_();
      } else {
        this->write_err_(ERR_CODE_ILLEGAL_ARG);
      }
    } else {
      static const uint8_t zero[16] = {};
      p->set_app_default_scope("", zero);
      this->write_ok_();
    }
  } else if (cmd == CMD_GET_DEFAULT_FLOOD_SCOPE) {
    this->out_[0] = RESP_CODE_DEFAULT_FLOOD_SCOPE;
    if (!this->default_scope_name_.empty()) {
      memset(&this->out_[1], 0, 31);
      strncpy((char *) &this->out_[1], this->default_scope_name_.c_str(), 30);
      memcpy(&this->out_[1 + 31], this->default_scope_.key, 16);
      this->write_(this->out_, 1 + 31 + 16);
    } else {
      this->write_(this->out_, 1);
    }
  } else if (cmd == CMD_SEND_CONTROL_DATA && len >= 2 && (f[1] & 0x80) != 0) {
    mesh::Packet *pkt = this->createControlData(&f[1], len - 1);
    if (pkt != nullptr) {
      this->sendZeroHop(pkt);
      this->write_ok_();
    } else {
      this->write_err_(ERR_CODE_TABLE_FULL);
    }
  } else if (cmd == CMD_SET_AUTOADD_CONFIG && len >= 2) {
    this->autoadd_config_ = f[1];
    if (len >= 3)
      this->autoadd_max_hops_ = std::min<uint8_t>(f[2], 64);
    this->write_ok_();
  } else if (cmd == CMD_GET_AUTOADD_CONFIG) {
    uint8_t b[3] = {RESP_CODE_AUTOADD_CONFIG, this->autoadd_config_, this->autoadd_max_hops_};
    this->write_(b, 3);
  } else if (cmd == CMD_GET_ALLOWED_REPEAT_FREQ) {
    // upstream's client repeat frequencies (kHz ranges), plus the YAML one with client_repeat
    std::vector<uint32_t> freqs;
    if (p->role() != ROLE_REPEATER) {
      freqs = {433000, 869495, 918000};
      if (p->yaml_client_repeat() && !MeshCoreComponent::repeat_freq_allowed(p->yaml_freq_khz()))
        freqs.push_back(p->yaml_freq_khz());
    }
    int i = 0;
    this->out_[i++] = RESP_ALLOWED_REPEAT_FREQ;
    for (uint32_t fk : freqs) {
      memcpy(&this->out_[i], &fk, 4);
      memcpy(&this->out_[i + 4], &fk, 4);
      i += 8;
    }
    this->write_(this->out_, i);
  } else if (cmd == CMD_SEND_RAW_PACKET && len >= 4) {
    mesh::Packet *pkt = this->obtainNewPacket();
    if (pkt == nullptr) {
      this->write_err_(ERR_CODE_TABLE_FULL);
    } else if (this->tryParsePacket(pkt, &f[2], len - 2)) {
      this->sendPacket(pkt, f[1], 0);
      this->write_ok_();
    } else {
      this->releasePacket(pkt);
      this->write_err_(ERR_CODE_ILLEGAL_ARG);
    }
  } else if (cmd == CMD_RUN_CLI_COMMAND && len >= 2) {
    f[len] = 0;
    char reply[MAX_FRAME_SIZE];
    this->handle_cli_((const char *) &f[1], reply, sizeof(reply));
    this->out_[0] = RESP_CODE_CLI_REPLY;
    size_t rlen = std::min<size_t>(strlen(reply), MAX_FRAME_SIZE - 1);
    memcpy(&this->out_[1], reply, rlen);
    this->write_(this->out_, 1 + rlen);
  } else {
    ESP_LOGD(TAG, "App command %u not supported", cmd);
    this->write_err_(ERR_CODE_UNSUPPORTED_CMD);
  }
}

}  // namespace meshcore
}  // namespace esphome
