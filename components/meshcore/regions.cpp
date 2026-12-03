// Flood scopes and repeater regions, after MeshCore's TransportKeyStore / RegionMap and simple_repeater:
// scoped flood packets carry a transport code made with the region's key; a repeater with regions forwards
// only floods of regions it allows (and unscoped ones, region "*", unless denied), answers in the scope of
// the request, and tells anonymous askers its regions, owner and clock.
#include "meshcore.h"

#include "esphome/core/log.h"

#include <SHA256.h>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore.regions";

static constexpr uint8_t ANON_REQ_TYPE_REGIONS = 0x01;
static constexpr uint8_t ANON_REQ_TYPE_OWNER = 0x02;
static constexpr uint8_t ANON_REQ_TYPE_BASIC = 0x03;  // just the clock
static constexpr uint32_t ANON_WINDOW_SECS = 180;      // answer at most 4 anonymous queries per 3 minutes
static constexpr uint8_t ANON_MAX_ANSWERS = 4;

bool ScopeKey::is_null() const {
  for (uint8_t b : this->key) {
    if (b != 0)
      return false;
  }
  return true;
}

uint16_t ScopeKey::code_for(const mesh::Packet *pkt) const {
  uint16_t code;
  SHA256 sha;
  sha.resetHMAC(this->key, sizeof(this->key));
  uint8_t type = pkt->getPayloadType();
  sha.update(&type, 1);
  sha.update(pkt->payload, pkt->payload_len);
  sha.finalizeHMAC(this->key, sizeof(this->key), &code, 2);
  if (code == 0) {  // 0000 and FFFF are reserved
    code++;
  } else if (code == 0xFFFF) {
    code--;
  }
  return code;
}

ScopeKey ScopeKey::for_region(const char *name) {
  ScopeKey k;
  std::string tag = name[0] == '#' ? name : std::string("#") + name;
  SHA256 sha;
  sha.update(tag.data(), tag.size());
  sha.finalize(k.key, sizeof(k.key));
  return k;
}

void EsphomeMesh::add_region(const char *name, bool flood) {
  Region r{};
  if (name[0] == '#')
    name++;
  strncpy(r.name, name, sizeof(r.name) - 1);
  r.key = ScopeKey::for_region(r.name);
  r.deny_flood = !flood;
  this->regions_.push_back(r);
}

// the region of each received packet, for allowPacketForward() and the scope of replies
mesh::DispatcherAction EsphomeMesh::onRecvPacket(mesh::Packet *pkt) {
  this->recv_region_ = RECV_REGION_NONE;
  bool unscoped = pkt->getRouteType() == ROUTE_TYPE_FLOOD ||
                  (pkt->getRouteType() == ROUTE_TYPE_TRANSPORT_FLOOD && pkt->transport_codes[0] == 0);
  if (unscoped) {
    if (this->unscoped_flood_ || !this->regions_enabled())
      this->recv_region_ = RECV_REGION_WILDCARD;
  } else if (pkt->getRouteType() == ROUTE_TYPE_TRANSPORT_FLOOD) {
    for (size_t i = 0; i < this->regions_.size(); i++) {
      if (!this->regions_[i].deny_flood && this->regions_[i].key.code_for(pkt) == pkt->transport_codes[0]) {
        this->recv_region_ = i;
        break;
      }
    }
  }
  return BaseChatMesh::onRecvPacket(pkt);
}

void EsphomeMesh::flood_scoped_(const ScopeKey &scope, mesh::Packet *pkt, uint32_t delay) {
  if (scope.is_null()) {
    this->sendFlood(pkt, delay, this->path_hash_size_);
  } else {
    uint16_t codes[2] = {scope.code_for(pkt), 0};
    this->sendFlood(pkt, codes, delay, this->path_hash_size_);
  }
}

void EsphomeMesh::flood_app_scope_(mesh::Packet *pkt, uint32_t delay) {
  if (this->send_unscoped_) {
    this->sendFlood(pkt, delay, this->path_hash_size_);
  } else {
    this->flood_scoped_(this->send_scope_.is_null() ? this->default_scope_ : this->send_scope_, pkt, delay);
  }
}

// as upstream sendFloodReply(): the request's region, else unscoped for an unscoped request, else the default
void EsphomeMesh::flood_reply_(mesh::Packet *pkt, uint32_t delay) {
  if (this->recv_region_ >= 0) {
    this->flood_scoped_(this->regions_[this->recv_region_].key, pkt, delay);
  } else if (this->recv_region_ == RECV_REGION_WILDCARD) {
    this->sendFlood(pkt, delay, this->path_hash_size_);
  } else {
    this->flood_scoped_(this->default_scope_, pkt, delay);
  }
}

// region names, as upstream RegionMap: all ("* F\n pl-krk F\n pl-tar\n", F = floods forwarded) or the
// allowed ones for anonymous askers ("*,pl-krk")
int EsphomeMesh::region_export_(char *dest, size_t size, bool allowed_only) const {
  size_t ofs = 0;
  auto put = [&](const char *name, bool flood, bool child) {
    if (allowed_only) {
      if (!flood || ofs + strlen(name) + 2 >= size)
        return;
      ofs += snprintf(&dest[ofs], size - ofs, "%s%s", ofs ? "," : "", name);
    } else if (ofs + strlen(name) + 5 < size) {
      ofs += snprintf(&dest[ofs], size - ofs, "%s%s%s\n", child ? " " : "", name, flood ? " F" : "");
    }
  };
  dest[0] = 0;
  put("*", this->unscoped_flood_ || !this->regions_enabled(), false);
  for (auto &r : this->regions_)
    put(r.name, !r.deny_flood, true);
  if (!allowed_only && ofs > 0)
    dest[--ofs] = 0;  // no trailing newline
  return ofs;
}

// anonymous queries (direct only), as simple_repeater: {reply path len}{reply path} after the type byte
uint8_t EsphomeMesh::handle_anon_query_(const mesh::Identity &sender, uint32_t ts, uint8_t type, const uint8_t *data,
                                        size_t len) {
  uint32_t now = this->getRTCClock()->getCurrentTime();
  if (now - this->anon_window_ >= ANON_WINDOW_SECS) {
    this->anon_window_ = now;
    this->anon_answers_ = 0;
  }
  if (this->anon_answers_ >= ANON_MAX_ANSWERS || len < 1 || !mesh::Packet::isValidPathLen(data[0]))
    return 0;
  uint8_t path_len = data[0];
  size_t path_bytes = (path_len & 63) * ((path_len >> 6) + 1);
  if (len < 1 + path_bytes)
    return 0;
  this->anon_answers_++;
  this->reply_path_len_ = path_len;
  mesh::Packet::writePath(this->reply_path_, &data[1], path_len);

  memcpy(this->reply_, &ts, 4);   // their timestamp, as a tag
  memcpy(&this->reply_[4], &now, 4);  // our clock
  char *text = (char *) &this->reply_[8];
  size_t room = sizeof(this->reply_) - 12;
  const char *what;
  uint8_t reply_len;
  switch (type) {
    case ANON_REQ_TYPE_REGIONS:
      what = "regions";
      reply_len = 8 + this->region_export_(text, room, true);
      break;
    case ANON_REQ_TYPE_OWNER:
      what = "owner";
      reply_len = 8 + std::min<int>(snprintf(text, room, "%s\n%s", this->parent_->node_name().c_str(),
                                             this->parent_->owner_info().c_str()),
                                    room - 1);
      break;
    default:
      what = "clock";
      this->reply_[8] = 0;  // features: not a bridge, forwarding on
      reply_len = 9;
      break;
  }
  ESP_LOGI(TAG, "Anonymous %s query from [%02X%02X%02X%02X] answered", what, sender.pub_key[0], sender.pub_key[1],
           sender.pub_key[2], sender.pub_key[3]);
  return reply_len;
}

}  // namespace meshcore
}  // namespace esphome
