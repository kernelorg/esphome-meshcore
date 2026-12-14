// Repeater server side, after MeshCore's examples/simple_repeater: login with the admin or guest password,
// an access list of logged-in clients, their status / telemetry / neighbour / owner requests, and a small
// admin CLI over the air. The node stays a chat node too: peer lookups cover contacts and logged-in clients.
#include "meshcore.h"

#include "esphome/core/log.h"
#include "esphome/core/application.h"

#include <helpers/AdvertDataHelpers.h>
#include <helpers/TxtDataHelpers.h>
#include <helpers/UTF8Helpers.h>

#include <algorithm>
#include <ctime>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore.repeater";

static constexpr uint8_t PERM_ACL_GUEST = 0;
static constexpr uint8_t PERM_ACL_READ_ONLY = 1;
static constexpr uint8_t PERM_ACL_ROLE_MASK = 3;
static constexpr uint8_t PERM_ACL_ADMIN = 3;
static constexpr uint8_t PERM_FREE = 0xFF;
static constexpr uint8_t FIRMWARE_VER_LEVEL = 2;
static constexpr uint32_t RESPONSE_DELAY_MS = 300;
static constexpr uint32_t ACK_DELAY_MS = 200;
static constexpr uint32_t CLI_REPLY_DELAY_MS = 600;
static constexpr const char *FIRMWARE_VERSION = "v1.19.0-esphome";
#ifdef MESHCORE_BUILD_DATE
static constexpr const char *FIRMWARE_BUILD_DATE = MESHCORE_BUILD_DATE;
#else
static constexpr const char *FIRMWARE_BUILD_DATE = __DATE__;
#endif
static constexpr uint8_t CTL_TYPE_NODE_DISCOVER_REQ = 0x80;
static constexpr uint8_t CTL_TYPE_NODE_DISCOVER_RESP = 0x90;
static constexpr uint32_t DISCOVER_WINDOW_SECS = 120;  // answer at most 4 discover requests per 2 minutes
static constexpr uint8_t DISCOVER_MAX_ANSWERS = 4;

enum : uint8_t {
  REQ_GET_STATUS = 0x01,
  REQ_KEEP_ALIVE = 0x02,
  REQ_GET_TELEMETRY = 0x03,
  REQ_GET_ACCESS_LIST = 0x05,
  REQ_GET_NEIGHBOURS = 0x06,
  REQ_GET_OWNER_INFO = 0x07,
  REQ_SUBSCRIBE = 0x08,
  REQ_UNSUBSCRIBE = 0x09,
};

// reply to REQ_GET_STATUS, as upstream's RepeaterStats
struct RepeaterStats {
  uint16_t batt_milli_volts;
  uint16_t curr_tx_queue_len;
  int16_t noise_floor;
  int16_t last_rssi;
  uint32_t n_packets_recv;
  uint32_t n_packets_sent;
  uint32_t total_air_time_secs;
  uint32_t total_up_time_secs;
  uint32_t n_sent_flood, n_sent_direct;
  uint32_t n_recv_flood, n_recv_direct;
  uint16_t err_events;
  int16_t last_snr;  // x4
  uint16_t n_direct_dups, n_flood_dups;
  uint32_t total_rx_air_time_secs;
  uint32_t n_recv_errors;
};

static std::string key_prefix(const uint8_t *key) {
  char buf[9];
  mesh::Utils::toHex(buf, key, 4);
  return buf;
}

bool EsphomeMesh::server_enabled_() const {
  return this->parent_->role() == ROLE_REPEATER &&
         (!this->parent_->admin_password().empty() || this->parent_->guest_enabled() ||
          !this->parent_->readonly_password().empty());
}

static const char *role_name_(uint8_t perms) {
  switch (perms & PERM_ACL_ROLE_MASK) {
    case PERM_ACL_ADMIN:
      return "admin";
    case PERM_ACL_READ_ONLY:
      return "read-only";
    default:
      return "guest";
  }
}

EsphomeMesh::AclClient *EsphomeMesh::acl_find_(const uint8_t *pub_key) {
  for (auto &c : this->acl_) {
    if (c.permissions != PERM_FREE && memcmp(c.id.pub_key, pub_key, PUB_KEY_SIZE) == 0)
      return &c;
  }
  return nullptr;
}

// a free slot, else (as upstream ClientACL) the least recently active guest / read-only login, else for an
// admin login the least recently active non-admin; admins are never evicted. nullptr if nothing fits.
EsphomeMesh::AclClient *EsphomeMesh::acl_put_(const mesh::Identity &id, bool shared_login) {
  AclClient *c = this->acl_find_(id.pub_key);
  if (c != nullptr)
    return c;
  AclClient *oldest = nullptr, *oldest_shared = nullptr;
  for (auto &e : this->acl_) {
    if (e.permissions == PERM_FREE) {
      c = &e;
      break;
    }
    if (e.is_admin())
      continue;
    if (e.shared_login && (oldest_shared == nullptr || e.last_activity < oldest_shared->last_activity))
      oldest_shared = &e;
    if (oldest == nullptr || e.last_activity < oldest->last_activity)
      oldest = &e;
  }
  if (c == nullptr)
    c = oldest_shared != nullptr ? oldest_shared : (shared_login ? nullptr : oldest);
  if (c == nullptr)
    return nullptr;
  memset(c, 0, sizeof(*c));
  c->id = id;
  c->permissions = PERM_ACL_GUEST;
  c->shared_login = shared_login;
  c->out_path_len = OUT_PATH_UNKNOWN;
  return c;
}

// ---------------------------------------------------------------- peer lookup: ACL clients, then contacts
// A node can be both a chat contact and a logged-in client (same key). Requests and CLI commands from a
// logged-in client go to the repeater server; plain messages and paths still reach the chat side.

int EsphomeMesh::searchPeersByHash(const uint8_t *hash) {
  int n = 0;
  for (int i = 0; i < ACL_SIZE && n < MAX_SEARCH_RESULTS / 2; i++) {
    if (this->acl_[i].permissions != PERM_FREE && this->acl_[i].id.isHashMatch(hash))
      this->acl_matches_[n++] = i;
  }
  this->acl_count_ = n;
  this->peer_total_ = n + BaseChatMesh::searchPeersByHash(hash);
  return this->peer_total_;
}

void EsphomeMesh::getPeerSharedSecret(uint8_t *dest_secret, int peer_idx) {
  if (peer_idx < this->acl_count_) {
    memcpy(dest_secret, this->acl_[this->acl_matches_[peer_idx]].shared_secret, PUB_KEY_SIZE);
  } else {
    BaseChatMesh::getPeerSharedSecret(dest_secret, peer_idx - this->acl_count_);
  }
}

// the chat-side match (BaseChatMesh index) for the peer with this shared secret, or -1
int EsphomeMesh::chat_peer_for_secret_(const uint8_t *secret, int total) {
  uint8_t other[PUB_KEY_SIZE];
  for (int j = 0; j < total - this->acl_count_; j++) {
    BaseChatMesh::getPeerSharedSecret(other, j);
    if (memcmp(other, secret, PUB_KEY_SIZE) == 0)
      return j;
  }
  return -1;
}

bool EsphomeMesh::onPeerPathRecv(mesh::Packet *packet, int sender_idx, const uint8_t *secret, uint8_t *path,
                                 uint8_t path_len, uint8_t extra_type, uint8_t *extra, uint8_t extra_len) {
  if (sender_idx >= this->acl_count_)
    return BaseChatMesh::onPeerPathRecv(packet, sender_idx - this->acl_count_, secret, path, path_len, extra_type,
                                        extra, extra_len);
  AclClient &c = this->acl_[this->acl_matches_[sender_idx]];
  c.out_path_len = mesh::Packet::copyPath(c.out_path, path, path_len);  // for direct replies
  c.last_activity = this->getRTCClock()->getCurrentTime();
  int j = this->chat_peer_for_secret_(secret, this->peer_total_);
  if (j >= 0)  // also a contact: its path and any ACK or response inside
    return BaseChatMesh::onPeerPathRecv(packet, j, secret, path, path_len, extra_type, extra, extra_len);
  return false;  // no reciprocal path
}

// direct-heard repeaters, for REQ_GET_NEIGHBOURS
void EsphomeMesh::onAdvertRecv(mesh::Packet *packet, const mesh::Identity &id, uint32_t timestamp,
                               const uint8_t *app_data, size_t app_data_len) {
  BaseChatMesh::onAdvertRecv(packet, id, timestamp, app_data, app_data_len);
  bool share = packet->hasTransportCodes() && packet->transport_codes[0] == 0 && packet->transport_codes[1] == 0;
  if (packet->getPathHashCount() != 0 || share)
    return;
  AdvertDataParser parser(app_data, app_data_len);
  if (!parser.isValid() || parser.getType() != ADV_TYPE_REPEATER)
    return;
  this->put_neighbour_(id, timestamp, packet->getSNR());
}

void EsphomeMesh::put_neighbour_(const mesh::Identity &id, uint32_t advert_timestamp, float snr) {
  Neighbour *n = &this->neighbours_[0];
  for (auto &e : this->neighbours_) {
    if (id.matches(e.id)) {
      n = &e;
      break;
    }
    if (e.heard_timestamp < n->heard_timestamp)
      n = &e;
  }
  n->id = id;
  n->advert_timestamp = advert_timestamp;
  n->heard_timestamp = this->getRTCClock()->getCurrentTime();
  n->snr = (int8_t) (snr * 4);
}

// node discovery (control packets, zero hop), as simple_repeater: answer requests for repeaters, and
// put the repeaters answering our own request ("discover.neighbors") in the neighbour table
void EsphomeMesh::repeater_control_(mesh::Packet *packet) {
  if (this->parent_->role() != ROLE_REPEATER || packet->payload_len < 6)
    return;
  uint8_t type = packet->payload[0] & 0xF0;
  uint32_t now = this->getRTCClock()->getCurrentTime();
  if (type == CTL_TYPE_NODE_DISCOVER_REQ) {
    uint8_t filter = packet->payload[1];
    uint32_t since = 0;
    if (packet->payload_len >= 10)
      memcpy(&since, &packet->payload[6], 4);
    if ((filter & (1 << ADV_TYPE_REPEATER)) == 0 || since > now)
      return;
    if (now - this->discover_window_ >= DISCOVER_WINDOW_SECS) {
      this->discover_window_ = now;
      this->discover_answers_ = 0;
    }
    if (this->discover_answers_ >= DISCOVER_MAX_ANSWERS)
      return;
    this->discover_answers_++;
    bool prefix_only = packet->payload[0] & 1;
    uint8_t data[6 + PUB_KEY_SIZE];
    data[0] = CTL_TYPE_NODE_DISCOVER_RESP | ADV_TYPE_REPEATER;
    data[1] = (uint8_t) packet->_snr;  // the inbound SNR (x4), for the requester
    memcpy(&data[2], &packet->payload[2], 4);  // its tag
    memcpy(&data[6], this->self_id.pub_key, PUB_KEY_SIZE);
    mesh::Packet *resp = this->createControlData(data, prefix_only ? 6 + 8 : 6 + PUB_KEY_SIZE);
    if (resp != nullptr) {
      this->sendZeroHop(resp, this->getRetransmitDelay(resp) * 4);  // several nodes may answer
      ESP_LOGI(TAG, "Discover request answered (SNR %.1f)", packet->getSNR());
    }
  } else if (type == CTL_TYPE_NODE_DISCOVER_RESP) {
    if ((packet->payload[0] & 0x0F) != ADV_TYPE_REPEATER || packet->payload_len < 6 + PUB_KEY_SIZE)
      return;
    if (this->discover_tag_ == 0 || this->millisHasNowPassed(this->discover_until_)) {
      this->discover_tag_ = 0;
      return;
    }
    uint32_t tag;
    memcpy(&tag, &packet->payload[2], 4);
    if (tag != this->discover_tag_)
      return;
    mesh::Identity id(&packet->payload[6]);
    if (id.matches(this->self_id))
      return;
    this->put_neighbour_(id, now, packet->getSNR());
    ESP_LOGI(TAG, "Discovered neighbour [%s], SNR %.1f", key_prefix(id.pub_key).c_str(), packet->getSNR());
  }
}

void EsphomeMesh::send_discover_req_() {
  uint8_t data[10];
  data[0] = CTL_TYPE_NODE_DISCOVER_REQ;  // full keys in the answers
  data[1] = 1 << ADV_TYPE_REPEATER;
  this->getRNG()->random(&data[2], 4);
  memcpy(&this->discover_tag_, &data[2], 4);
  this->discover_until_ = this->futureMillis(60000);
  memset(&data[6], 0, 4);  // since: any
  mesh::Packet *pkt = this->createControlData(data, sizeof(data));
  if (pkt != nullptr)
    this->sendZeroHop(pkt);
}

// ---------------------------------------------------------------- login

uint8_t EsphomeMesh::handle_login_(const mesh::Identity &sender, const uint8_t *secret, uint32_t ts,
                                   const char *password, bool is_flood) {
  MeshCoreComponent *p = this->parent_;
  AclClient *client = nullptr;
  if (password[0] == 0)  // blank password: fine for a client already logged in
    client = this->acl_find_(sender.pub_key);
  if (client == nullptr) {
    uint8_t perms;
    if (!p->admin_password().empty() && p->admin_password() == password) {
      perms = PERM_ACL_ADMIN;
    } else if (!p->readonly_password().empty() && p->readonly_password() == password) {
      perms = PERM_ACL_READ_ONLY;
    } else if (p->guest_enabled() && p->guest_password() == password) {
      perms = PERM_ACL_GUEST;
    } else {
      ESP_LOGW(TAG, "Login from [%s] refused: wrong password", key_prefix(sender.pub_key).c_str());
      return 0;
    }
    bool shared = perms != PERM_ACL_ADMIN;
    client = this->acl_put_(sender, shared);
    if (client == nullptr) {
      ESP_LOGW(TAG, "Login from [%s] refused: access list full of admins", key_prefix(sender.pub_key).c_str());
      return 0;
    }
    if (ts <= client->last_timestamp) {
      ESP_LOGW(TAG, "Login from [%s] refused: replayed", key_prefix(sender.pub_key).c_str());
      return 0;
    }
    client->last_timestamp = ts;
    if (!shared || client->shared_login) {  // a shared password does not change an admin's entry
      client->permissions = perms;
      client->shared_login = shared;
    }
    memcpy(client->shared_secret, secret, PUB_KEY_SIZE);
    ESP_LOGI(TAG, "Login from [%s] as %s", key_prefix(sender.pub_key).c_str(), role_name_(client->permissions));
  }
  client->last_activity = this->getRTCClock()->getCurrentTime();
  if (is_flood)
    client->out_path_len = OUT_PATH_UNKNOWN;  // to be rediscovered

  uint32_t now = this->getRTCClock()->getCurrentTimeUnique();
  memcpy(this->reply_, &now, 4);
  this->reply_[4] = RESP_SERVER_LOGIN_OK;
  this->reply_[5] = 0;  // legacy keep-alive
  this->reply_[6] = client->is_admin() ? 1 : 0;
  this->reply_[7] = client->permissions;
  this->getRNG()->random(&this->reply_[8], 4);
  this->reply_[12] = FIRMWARE_VER_LEVEL;
  return 13;
}

void EsphomeMesh::onAnonDataRecv(mesh::Packet *packet, const uint8_t *secret, const mesh::Identity &sender,
                                 uint8_t *data, size_t len) {
  if (packet->getPayloadType() != PAYLOAD_TYPE_ANON_REQ || this->parent_->role() != ROLE_REPEATER || len < 5)
    return;
  uint32_t ts;
  memcpy(&ts, data, 4);
  data[len] = 0;
  uint8_t reply_len;
  this->reply_path_len_ = 0xFF;
  if (data[4] == 0 || data[4] >= ' ') {  // a password: login
    if (!this->server_enabled_())
      return;
    reply_len = this->handle_login_(sender, secret, ts, (const char *) &data[4], packet->isRouteFlood());
  } else if (packet->isRouteDirect()) {  // regions / owner / clock query
    reply_len = this->handle_anon_query_(sender, ts, data[4], &data[5], len - 5);
  } else {
    return;
  }
  if (reply_len == 0)
    return;
  // reply route as upstream: path return for a flood request, else the supplied path, the client's
  // stored path, or flood
  AclClient *c = this->acl_find_(sender.pub_key);
  if (packet->isRouteFlood()) {
    // tell the sender the path to us, with the reply inside
    mesh::Packet *path = this->createPathReturn(sender, secret, packet->path, packet->path_len, PAYLOAD_TYPE_RESPONSE,
                                                this->reply_, reply_len);
    if (path != nullptr)
      this->flood_reply_(path, RESPONSE_DELAY_MS);
    return;
  }
  mesh::Packet *reply = this->createDatagram(PAYLOAD_TYPE_RESPONSE, sender, secret, this->reply_, reply_len);
  if (reply == nullptr)
    return;
  if (this->reply_path_len_ != 0xFF) {
    this->sendDirect(reply, this->reply_path_, this->reply_path_len_, RESPONSE_DELAY_MS);
  } else if (c != nullptr && c->out_path_len != OUT_PATH_UNKNOWN) {
    this->sendDirect(reply, c->out_path, c->out_path_len, RESPONSE_DELAY_MS);
  } else {
    this->flood_reply_(reply, RESPONSE_DELAY_MS);
  }
}

// ---------------------------------------------------------------- requests and CLI from logged-in clients

void EsphomeMesh::server_reply_(AclClient *c, const uint8_t *secret, mesh::Packet *req, const uint8_t *data,
                                size_t len, uint8_t payload_type, uint32_t delay) {
  if (req->isRouteFlood() && payload_type == PAYLOAD_TYPE_RESPONSE) {
    mesh::Packet *path =
        this->createPathReturn(c->id, secret, req->path, req->path_len, PAYLOAD_TYPE_RESPONSE, data, len);
    if (path != nullptr)
      this->flood_reply_(path, delay);
    return;
  }
  mesh::Packet *reply = this->createDatagram(payload_type, c->id, secret, data, len);
  if (reply == nullptr)
    return;
  if (c->out_path_len != OUT_PATH_UNKNOWN) {
    this->sendDirect(reply, c->out_path, c->out_path_len, delay);
  } else {
    this->flood_reply_(reply, delay);
  }
}

int EsphomeMesh::handle_request_(AclClient *client, uint32_t ts, const uint8_t *payload, size_t len) {
  MeshCoreComponent *p = this->parent_;
  memcpy(this->reply_, &ts, 4);  // the sender's timestamp comes back as a tag
  switch (payload[0]) {
    case REQ_GET_STATUS: {
      RepeaterStats st{};
      st.batt_milli_volts = p->battery_millivolts();
      st.curr_tx_queue_len = this->_mgr->getOutboundTotal();
      st.noise_floor = (int16_t) this->_radio->getNoiseFloor();
      st.last_rssi = (int16_t) this->_radio->getLastRSSI();
      st.n_packets_recv = p->radio().rx_count();
      st.n_packets_sent = p->radio().tx_count();
      st.total_air_time_secs = this->getTotalAirTime() / 1000;
      st.total_up_time_secs = this->_ms->getMillis() / 1000;
      st.n_sent_flood = this->getNumSentFlood();
      st.n_sent_direct = this->getNumSentDirect();
      st.n_recv_flood = this->getNumRecvFlood();
      st.n_recv_direct = this->getNumRecvDirect();
      st.err_events = this->_err_flags;
      st.last_snr = (int16_t) (this->_radio->getLastSNR() * 4);
      st.total_rx_air_time_secs = this->getReceiveAirTime() / 1000;
      st.n_direct_dups = std::min<uint32_t>(p->tables().direct_dups(), 0xFFFF);
      st.n_flood_dups = std::min<uint32_t>(p->tables().flood_dups(), 0xFFFF);
      st.n_recv_errors = p->radio().recv_errors();
      memcpy(&this->reply_[4], &st, sizeof(st));
      return 4 + sizeof(st);
    }
    case REQ_GET_TELEMETRY: {
      // Cayenne LPP as simple_repeater: guests get the base telemetry (battery), read-only and admin logins
      // also the sensors (unless their inverse mask leaves them out)
      uint8_t mask = len >= 2 ? ~payload[1] : 0xFF;
      bool env = (client->permissions & PERM_ACL_ROLE_MASK) != PERM_ACL_GUEST && (mask & 0x04);
      return 4 + p->build_telemetry(&this->reply_[4], std::min<size_t>(128, sizeof(this->reply_) - 4), false, env);
    }
    case REQ_GET_ACCESS_LIST: {
      if (!client->is_admin() || len < 3 || payload[1] != 0 || payload[2] != 0)
        return 0;
      int ofs = 4;
      for (auto &c : this->acl_) {
        if (c.permissions == PERM_FREE || ofs + 7 > (int) sizeof(this->reply_) - 4)
          continue;
        memcpy(&this->reply_[ofs], c.id.pub_key, 6);
        ofs += 6;
        this->reply_[ofs++] = c.permissions;
      }
      return ofs;
    }
    case REQ_GET_NEIGHBOURS: {
      if (len < 7 || payload[1] != 0)
        return 0;
      uint8_t count = payload[2];
      uint16_t offset;
      memcpy(&offset, &payload[3], 2);
      uint8_t order = payload[5];
      uint8_t prefix_len = std::min<uint8_t>(payload[6], PUB_KEY_SIZE);
      Neighbour *sorted[NEIGHBOURS_SIZE];
      int16_t total = 0;
      for (auto &n : this->neighbours_) {
        if (n.heard_timestamp > 0)
          sorted[total++] = &n;
      }
      std::sort(sorted, sorted + total, [order](const Neighbour *a, const Neighbour *b) {
        switch (order) {
          case 1:
            return a->heard_timestamp < b->heard_timestamp;
          case 2:
            return a->snr > b->snr;
          case 3:
            return a->snr < b->snr;
          default:
            return a->heard_timestamp > b->heard_timestamp;
        }
      });
      uint8_t results[130];
      int rofs = 0;
      int16_t n_results = 0;
      uint32_t now = this->getRTCClock()->getCurrentTime();
      for (int i = 0; i < count && i + offset < total; i++) {
        if (rofs + prefix_len + 5 > (int) sizeof(results))
          break;
        Neighbour *n = sorted[i + offset];
        uint32_t ago = now - n->heard_timestamp;
        memcpy(&results[rofs], n->id.pub_key, prefix_len);
        rofs += prefix_len;
        memcpy(&results[rofs], &ago, 4);
        rofs += 4;
        results[rofs++] = (uint8_t) n->snr;
        n_results++;
      }
      int ofs = 4;
      memcpy(&this->reply_[ofs], &total, 2);
      ofs += 2;
      memcpy(&this->reply_[ofs], &n_results, 2);
      ofs += 2;
      memcpy(&this->reply_[ofs], results, rofs);
      return ofs + rofs;
    }
    case REQ_GET_OWNER_INFO: {
      int n = snprintf((char *) &this->reply_[4], sizeof(this->reply_) - 4, "%s\n%s\n%s", FIRMWARE_VERSION,
                       p->node_name().c_str(), p->owner_info().c_str());
      return 4 + std::min<int>(n, sizeof(this->reply_) - 5);
    }
    case REQ_SUBSCRIBE:
      // telemetry pushes: upstream sends them scoped to a region; without regions here this is the
      // upstream answer for a repeater without a default region (expiry 0: refused)
      if ((client->permissions & PERM_ACL_ROLE_MASK) < PERM_ACL_READ_ONLY || len < 9)
        return 0;
      memset(&this->reply_[4], 0, 4);
      return 8;
    case REQ_UNSUBSCRIBE:
      if ((client->permissions & PERM_ACL_ROLE_MASK) < PERM_ACL_READ_ONLY)
        return 0;
      memset(&this->reply_[4], 0, 8);
      this->getRNG()->random(&this->reply_[12], 2);
      return 14;
    default:
      return 0;
  }
}

void EsphomeMesh::handle_admin_cli_(const char *cmd, char *reply, size_t size) {
  MeshCoreComponent *p = this->parent_;
  while (*cmd == ' ')
    cmd++;
  // optional "NN|" sequence prefix of the apps' CLI: strip it and reflect it in the reply, as upstream
  if (strlen(cmd) > 4 && cmd[2] == '|' && size > 4) {
    memcpy(reply, cmd, 3);
    reply += 3;
    size -= 3;
    cmd += 3;
  }
  const EsphomeRadio &r = p->radio();
  if (strcmp(cmd, "ver") == 0) {
    snprintf(reply, size, "%s (Build: %s)", FIRMWARE_VERSION, FIRMWARE_BUILD_DATE);
  } else if (strcmp(cmd, "clock") == 0) {
    time_t t = this->getRTCClock()->getCurrentTime();
    struct tm tm;
    gmtime_r(&t, &tm);
    snprintf(reply, size, "%02d:%02d - %d/%d/%d UTC", tm.tm_hour, tm.tm_min, tm.tm_mday, tm.tm_mon + 1,
             tm.tm_year + 1900);
  } else if (strncmp(cmd, "time ", 5) == 0) {
    uint32_t secs = strtoul(&cmd[5], nullptr, 10);
    uint32_t curr = this->getRTCClock()->getCurrentTime();
    if (secs > curr) {
      this->getRTCClock()->setCurrentTime(secs);
      snprintf(reply, size, "OK - clock set");
    } else {
      snprintf(reply, size, "ERR: clock cannot go backwards");
    }
  } else if (strcmp(cmd, "advert") == 0) {
    p->send_advert(true);
    snprintf(reply, size, "OK - Advert sent");
  } else if (strcmp(cmd, "reboot") == 0) {
    snprintf(reply, size, "OK - rebooting");
    App.safe_reboot();
  } else if (strncmp(cmd, "discover.neighbors", 18) == 0) {
    const char *sub = cmd + 18;
    while (*sub == ' ')
      sub++;
    if (*sub != 0) {
      snprintf(reply, size, "Err - discover.neighbors has no options");
    } else {
      this->send_discover_req_();
      snprintf(reply, size, "OK - Discover sent");
    }
  } else if (strcmp(cmd, "neighbors") == 0 || strcmp(cmd, "neighbours") == 0) {
    size_t ofs = 0;
    uint32_t now = this->getRTCClock()->getCurrentTime();
    reply[0] = 0;
    for (auto &n : this->neighbours_) {
      if (n.heard_timestamp == 0 || ofs + 24 > size)
        continue;
      char hex[9];
      mesh::Utils::toHex(hex, n.id.pub_key, 4);
      ofs += snprintf(&reply[ofs], size - ofs, "%s%s:%lu:%d", ofs ? "\n" : "", hex,
                      (unsigned long) (now - n.heard_timestamp), n.snr);
    }
    if (ofs == 0)
      snprintf(reply, size, "-none-");
  } else if (strcmp(cmd, "get name") == 0) {
    snprintf(reply, size, "> %s", p->node_name().c_str());
  } else if (strcmp(cmd, "get radio") == 0) {
    snprintf(reply, size, "> %.3f,%.1f,%u,%u", p->freq_hz() / 1e6, r.bandwidth_hz() / 1000.0, r.spreading_factor(),
             r.coding_rate());
  } else if (strcmp(cmd, "get freq") == 0) {
    snprintf(reply, size, "> %.3f", p->freq_hz() / 1e6);
  } else if (strcmp(cmd, "get tx") == 0) {
    snprintf(reply, size, "> %d", p->tx_power());
  } else if (strcmp(cmd, "get af") == 0) {
    snprintf(reply, size, "> %.1f", p->airtime_factor());
  } else if (strcmp(cmd, "get repeat") == 0) {
    snprintf(reply, size, "> on");
  } else if (strcmp(cmd, "get lat") == 0) {
    snprintf(reply, size, "> %.6f", p->latitude());
  } else if (strcmp(cmd, "get lon") == 0) {
    snprintf(reply, size, "> %.6f", p->longitude());
  } else if (strcmp(cmd, "get advert.interval") == 0) {
    snprintf(reply, size, "> 0");  // minutes; no periodic zero-hop adverts
  } else if (strcmp(cmd, "get flood.advert.interval") == 0) {
    snprintf(reply, size, "> %lu", (unsigned long) (p->advert_interval_ms() / 3600000));  // hours
  } else if (strcmp(cmd, "get dutycycle") == 0) {
    int dc = (int) (1000.0f / (p->airtime_factor() + 1.0f) + 0.5f);
    snprintf(reply, size, "> %d.%d%%", dc / 10, dc % 10);
  } else if (strcmp(cmd, "get multi.acks") == 0) {
    snprintf(reply, size, "> 0");
  } else if (strcmp(cmd, "get allow.read.only") == 0) {
    snprintf(reply, size, "> off");  // upstream uses it in room servers only
  } else if (strcmp(cmd, "get guest.password") == 0) {
    snprintf(reply, size, "> %s", p->guest_enabled() ? p->guest_password().c_str() : "");
  } else if (strcmp(cmd, "get ro.password") == 0) {
    snprintf(reply, size, "> %s", p->readonly_password().c_str());
  } else if (strcmp(cmd, "get loop.detect") == 0) {
    static const char *const MODES[] = {"off", "minimal", "moderate", "strict"};
    snprintf(reply, size, "> %s", MODES[p->loop_detect() & 3]);
  } else if (strcmp(cmd, "get flood.max") == 0) {
    snprintf(reply, size, "> %u", p->flood_max());
  } else if (strcmp(cmd, "get flood.max.unscoped") == 0) {
    snprintf(reply, size, "> %u", p->flood_max_unscoped());
  } else if (strcmp(cmd, "get flood.max.advert") == 0) {
    snprintf(reply, size, "> %u", p->flood_max_advert());
  } else if (strcmp(cmd, "get rxdelay") == 0) {
    snprintf(reply, size, "> 10.0");  // MeshCore's Dispatcher::calcRxDelay() is upstream rxdelay 10
  } else if (strcmp(cmd, "get txdelay") == 0) {
    snprintf(reply, size, "> 0.52");  // Mesh::getRetransmitDelay(): random 0..4 x 0.52 x airtime
  } else if (strcmp(cmd, "get direct.txdelay") == 0) {
    snprintf(reply, size, "> 0.0");  // direct packets are forwarded without delay
  } else if (strcmp(cmd, "get cad") == 0) {
    snprintf(reply, size, "> off");  // the radio's preamble detection holds a send instead
  } else if (strcmp(cmd, "get radio.rxgain") == 0) {
    snprintf(reply, size, "> %s", p->radio().rx_gain_register() == 0x96 ? "on" : "off");  // as read back
  } else if (strcmp(cmd, "get int.thresh") == 0 || strcmp(cmd, "get agc.reset.interval") == 0) {
    snprintf(reply, size, "> 0");
  } else if (strcmp(cmd, "get adc.multiplier") == 0) {
    snprintf(reply, size, "Error: unsupported");
  } else if (strcmp(cmd, "get extra.sf") == 0) {
    snprintf(reply, size, "No extra SF configured");
  } else if (strcmp(cmd, "region") == 0) {
    this->region_export_(reply, size, false);
  } else if (strncmp(cmd, "region get ", 11) == 0) {
    const char *name = cmd[11] == '#' ? cmd + 12 : cmd + 11;
    const Region *found = nullptr;
    for (auto &r : this->regions_) {
      if (strcmp(r.name, name) == 0)
        found = &r;
    }
    if (strcmp(name, "*") == 0) {
      snprintf(reply, size, " * %s", this->unscoped_flood_ || !this->regions_enabled() ? "F" : "");
    } else if (found != nullptr) {
      snprintf(reply, size, " %s %s", found->name, found->deny_flood ? "" : "F");
    } else {
      snprintf(reply, size, "Err - unknown region");
    }
  } else if (strcmp(cmd, "region default") == 0) {
    snprintf(reply, size, " default scope is %s",
             this->default_scope_name_.empty() ? "<null>" : this->default_scope_name_.c_str());
  } else if (strcmp(cmd, "region home") == 0) {
    snprintf(reply, size, " home is *");
  } else if (strncmp(cmd, "region ", 7) == 0) {
    snprintf(reply, size, "Error: configured in ESPHome YAML");
  } else if (strcmp(cmd, "get owner.info") == 0) {
    size_t o = snprintf(reply, size, "> ");
    for (char ch : p->owner_info()) {
      if (o + 1 >= size)
        break;
      reply[o++] = ch == '\n' ? '|' : ch;
    }
    reply[o] = 0;
  } else if (strcmp(cmd, "get path.hash.mode") == 0) {
    snprintf(reply, size, "> %u", this->path_hash_size_ - 1);
  } else if (strcmp(cmd, "get advert.loc") == 0) {
    snprintf(reply, size, "> %s", p->advert_loc_policy() ? "share" : "none");
  } else if (strcmp(cmd, "get role") == 0) {
    snprintf(reply, size, "> repeater");
  } else if (strncmp(cmd, "set ", 4) == 0 || strncmp(cmd, "password ", 9) == 0) {
    snprintf(reply, size, "Error: configured in ESPHome YAML");
  } else {
    snprintf(reply, size, "Unknown command");
  }
}

void EsphomeMesh::onPeerDataRecv(mesh::Packet *packet, uint8_t type, int sender_idx, const uint8_t *secret,
                                 uint8_t *data, size_t len) {
  if (sender_idx >= this->acl_count_) {
    BaseChatMesh::onPeerDataRecv(packet, type, sender_idx - this->acl_count_, secret, data, len);
    return;
  }
  AclClient *c = &this->acl_[this->acl_matches_[sender_idx]];
  if (len < 5)
    return;
  uint32_t ts;
  memcpy(&ts, data, 4);
  // plain text from a logged-in client that is also a contact is a chat message, not a command
  if (type != PAYLOAD_TYPE_REQ && !(type == PAYLOAD_TYPE_TXT_MSG && c->is_admin() &&
                                    ((data[4] >> 2) == TXT_TYPE_CLI_DATA || (data[4] >> 2) == TXT_TYPE_CLI_COMMAND))) {
    int j = this->chat_peer_for_secret_(secret, this->peer_total_);
    if (j >= 0) {
      BaseChatMesh::onPeerDataRecv(packet, type, j, secret, data, len);
      return;
    }
  }

  if (type == PAYLOAD_TYPE_REQ) {
    if (ts <= c->last_req_timestamp)
      return;  // replay
    int reply_len = this->handle_request_(c, ts, &data[4], len - 4);
    if (reply_len == 0)
      return;
    c->last_req_timestamp = ts;
    c->last_activity = this->getRTCClock()->getCurrentTime();
    static const char *const REQ_NAMES[] = {"?", "status", "keep-alive", "telemetry", "?", "access list",
                                            "neighbours", "owner info", "subscribe", "unsubscribe"};
    ESP_LOGI(TAG, "%s request from [%s] (%s), %d-byte reply %s", data[4] < 10 ? REQ_NAMES[data[4]] : "?",
             key_prefix(c->id.pub_key).c_str(), role_name_(c->permissions), reply_len,
             packet->isRouteFlood() ? "with path (flood)" : (c->out_path_len != OUT_PATH_UNKNOWN ? "direct" : "flood"));
    this->server_reply_(c, secret, packet, this->reply_, reply_len, PAYLOAD_TYPE_RESPONSE, RESPONSE_DELAY_MS);
  } else if (type == PAYLOAD_TYPE_TXT_MSG && c->is_admin()) {  // admin CLI
    uint8_t flags = data[4] >> 2;
    if (!(flags == TXT_TYPE_PLAIN || flags == TXT_TYPE_CLI_DATA || flags == TXT_TYPE_CLI_COMMAND))
      return;
    if (!mesh::isValidUtf8TextAndPadding(&data[5], len - 5)) {
      ESP_LOGW(TAG, "Admin [%s]: invalid text dropped", key_prefix(c->id.pub_key).c_str());
      this->_err_flags |= ERR_EVENT_DIAG1;  // reported in the next status
      return;
    }
    if (this->reply_echo_.matches(data, 5 + strnlen((const char *) &data[5], len - 5))) {
      ESP_LOGW(TAG, "Admin [%s]: our own CLI reply came back, dropped", key_prefix(c->id.pub_key).c_str());
      return;
    }
    if (ts < c->last_timestamp)
      return;  // replay
    bool retry = ts == c->last_timestamp;
    c->last_timestamp = ts;
    c->last_activity = this->getRTCClock()->getCurrentTime();
    data[len] = 0;
    const char *command = (const char *) &data[5];
    if (flags == TXT_TYPE_PLAIN) {  // legacy CLI: ACK the text
      uint32_t ack;
      mesh::Utils::sha256((uint8_t *) &ack, 4, data, 5 + strlen(command), c->id.pub_key, PUB_KEY_SIZE);
      mesh::Packet *a = this->createAck(ack);
      if (a != nullptr) {
        if (c->out_path_len == OUT_PATH_UNKNOWN)
          this->flood_reply_(a, ACK_DELAY_MS);
        else
          this->sendDirect(a, c->out_path, c->out_path_len, ACK_DELAY_MS);
      }
    }
    if (retry)
      return;
    uint8_t temp[169];  // 5-byte header + 3-byte reflected CLI prefix + 160-byte reply + NUL
    char *reply = (char *) &temp[5];
    this->handle_admin_cli_(command, reply, sizeof(temp) - 5);
    ESP_LOGI(TAG, "Admin [%s]: '%s' -> %s", key_prefix(c->id.pub_key).c_str(), command, reply);
    size_t rlen = strlen(reply);
    if (rlen == 0)
      return;
    uint32_t now = this->getRTCClock()->getCurrentTimeUnique();
    if (now == ts)
      now++;
    memcpy(temp, &now, 4);
    temp[4] = TXT_TYPE_CLI_DATA << 2;
    this->reply_echo_.note(temp, 5 + rlen);
    mesh::Packet *r = this->createDatagram(PAYLOAD_TYPE_TXT_MSG, c->id, secret, temp, 5 + rlen);
    if (r == nullptr)
      return;
    if (c->out_path_len == OUT_PATH_UNKNOWN)
      this->flood_reply_(r, CLI_REPLY_DELAY_MS);
    else
      this->sendDirect(r, c->out_path, c->out_path_len, CLI_REPLY_DELAY_MS);
  }
}

}  // namespace meshcore
}  // namespace esphome
