#pragma once

#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/core/preferences.h"
#include "esphome/core/helpers.h"
#include "esphome/components/sx126x/sx126x.h"

#include <Mesh.h>
#include <helpers/BaseChatMesh.h>
#include <helpers/StaticPoolPacketManager.h>

#include <deque>
#include <string>
#include <vector>

namespace esphome {
namespace meshcore {

// ---------------------------------------------------------------- platform glue for the MeshCore stack

// mesh::Radio on the ESPHome sx126x component. ESPHome transmits synchronously, so a send is
// complete when startSendRaw() returns; received packets are queued by the sx126x listener.
class EsphomeRadio : public mesh::Radio, public sx126x::SX126xListener {
 public:
  void set_sx126x(sx126x::SX126x *sx);
  void set_lora_params(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint16_t preamble) {
    this->sf_ = sf;
    this->bw_hz_ = bw_hz;
    this->cr_ = cr;
    this->preamble_ = preamble;
  }

  int recvRaw(uint8_t *bytes, int sz) override;
  uint32_t getEstAirtimeFor(int len_bytes) override;
  float packetScore(float snr, int packet_len) override;
  bool startSendRaw(const uint8_t *bytes, int len) override;
  bool isSendComplete() override { return this->send_done_; }
  void onSendFinished() override { this->send_done_ = false; }
  bool isInRecvMode() const override { return true; }
  float getLastRSSI() const override { return this->last_rssi_; }
  float getLastSNR() const override { return this->last_snr_; }

  void on_packet(const std::vector<uint8_t> &packet, float rssi, float snr) override;

  uint32_t rx_count() const { return this->rx_count_; }
  uint32_t tx_count() const { return this->tx_count_; }

 protected:
  struct RxPacket {
    std::vector<uint8_t> data;
    float rssi;
    float snr;
  };
  sx126x::SX126x *sx126x_{nullptr};
  std::deque<RxPacket> rx_q_;
  bool send_done_{false};
  float last_rssi_{0};
  float last_snr_{0};
  uint8_t sf_{8};
  uint32_t bw_hz_{62500};
  uint8_t cr_{5};
  uint16_t preamble_{16};
  uint32_t rx_count_{0};
  uint32_t tx_count_{0};
};

class IdfMillis : public mesh::MillisecondClock {
 public:
  unsigned long getMillis() override;
};

class IdfRNG : public mesh::RNG {
 public:
  void random(uint8_t *dest, size_t sz) override;
};

// UNIX time: the system clock once ESPHome time has synced it; otherwise, as MeshCore's clock on
// boards without an RTC, counted from a base (the firmware build time) that the mesh can move forward
class IdfRTC : public mesh::RTCClock {
 public:
  uint32_t getCurrentTime() override;
  void setCurrentTime(uint32_t time) override;
  void set_base(uint32_t base) { this->offset_ = base; }
  static bool system_time_valid();

 protected:
  int64_t offset_{0};  // UNIX time minus uptime seconds
};

// Recently seen packet hashes (duplicate suppression), as MeshCore's SimpleMeshTables
class HashTables : public mesh::MeshTables {
 public:
  HashTables() { memset(this->hashes_, 0, sizeof(this->hashes_)); }
  bool wasSeen(const mesh::Packet *packet) override;
  void markSeen(const mesh::Packet *packet) override;
  void clear(const mesh::Packet *packet) override;

 protected:
  static constexpr int MAX_HASHES = 128 + 32;
  uint8_t hashes_[MAX_HASHES * MAX_HASH_SIZE];
  int next_{0};
};

// ---------------------------------------------------------------- the component

enum Role : uint8_t { ROLE_CLIENT = 0, ROLE_REPEATER = 1 };

class MeshCoreComponent;

// BaseChatMesh with the callbacks routed back to the ESPHome component
class EsphomeMesh : public BaseChatMesh {
 public:
  EsphomeMesh(MeshCoreComponent *parent, mesh::Radio &radio, mesh::MillisecondClock &ms, mesh::RNG &rng,
              mesh::RTCClock &rtc, mesh::PacketManager &mgr, mesh::MeshTables &tables)
      : BaseChatMesh(radio, ms, rng, rtc, mgr, tables), parent_(parent) {}

  mesh::LocalIdentity &identity() { return this->self_id; }
  void begin_mesh() { BaseChatMesh::begin(); }
  mesh::Packet *create_advert(uint8_t type, const char *name, bool with_pos, double lat, double lon);
  void send_flood(mesh::Packet *pkt, uint32_t delay = 0) { this->sendFlood(pkt, delay); }
  void send_zero_hop(mesh::Packet *pkt, uint32_t delay = 0) { this->sendZeroHop(pkt, delay); }
  int num_contacts_raw() const { return this->getNumContacts(); }

  uint32_t expected_ack{0};

 protected:
  float getAirtimeBudgetFactor() const override;
  bool allowPacketForward(const mesh::Packet *packet) override;
  void logRx(mesh::Packet *packet, int len, float score) override;
  void logTx(mesh::Packet *packet, int len) override;
  void logTxFail(mesh::Packet *packet, int len) override;

  void onDiscoveredContact(ContactInfo &contact, bool is_new, uint8_t path_len, const uint8_t *path) override;
  ContactInfo *processAck(const uint8_t *data) override;
  void onContactPathUpdated(const ContactInfo &contact) override;
  void onMessageRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                     const char *text) override;
  void onCommandDataRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                         const char *text) override {}
  void onCLICommandRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp, const char *text,
                        char *reply) override {}
  void onSignedMessageRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                           const uint8_t *sender_prefix, const char *text) override;
  uint32_t calcFloodTimeoutMillisFor(uint32_t pkt_airtime_millis) const override;
  uint32_t calcDirectTimeoutMillisFor(uint32_t pkt_airtime_millis, uint8_t path_len) const override;
  void onSendTimeout() override;
  void onChannelMessageRecv(const mesh::GroupChannel &channel, mesh::Packet *pkt, uint32_t timestamp,
                            const char *text) override;
  uint8_t onContactRequest(const ContactInfo &contact, uint32_t sender_timestamp, const uint8_t *data, uint8_t len,
                           uint8_t *reply) override {
    return 0;
  }
  void onContactResponse(const ContactInfo &contact, const uint8_t *data, uint8_t len) override {}

  MeshCoreComponent *parent_;
};

class MeshCoreComponent : public Component {
 public:
  float get_setup_priority() const override { return setup_priority::DATA; }
  void setup() override;
  void loop() override;
  void dump_config() override;

  void set_radio(sx126x::SX126x *sx) { this->radio_.set_sx126x(sx); }
  void set_lora_params(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint16_t preamble) {
    this->radio_.set_lora_params(sf, bw_hz, cr, preamble);
  }
  void set_node_name(const std::string &name) { this->node_name_ = name; }
  void set_role(Role role) { this->role_ = role; }
  void set_position(double lat, double lon) {
    this->lat_ = lat;
    this->lon_ = lon;
    this->has_position_ = true;
  }
  void set_private_key(const std::vector<uint8_t> &key) { this->config_key_ = key; }
  void set_advert_interval(uint32_t ms) { this->advert_interval_ms_ = ms; }
  void set_airtime_factor(float f) { this->airtime_factor_ = f; }
  void set_build_time(uint32_t t) { this->rtc_.set_base(t); }
  void add_channel(const std::string &name, const std::vector<uint8_t> &secret);

  // actions
  bool send_channel_message(const std::string &channel, const std::string &text);
  bool send_direct_message(const std::string &to, const std::string &text);
  void send_advert(bool flood);

  void add_on_message_callback(std::function<void(std::string, std::string, std::string)> &&cb) {
    this->message_callback_.add(std::move(cb));
  }

  // callbacks from EsphomeMesh
  void on_message(const std::string &sender, const std::string &channel, const std::string &text) {
    this->message_callback_.call(sender, channel, text);
  }
  void contacts_changed() { this->contacts_dirty_since_ = millis() | 1; }
  Role role() const { return this->role_; }
  float airtime_factor() const { return this->airtime_factor_; }

  std::string public_key_hex() const;

 protected:
  void load_identity_();
  void load_contacts_();
  void save_contacts_();
  ContactInfo *find_contact_(const std::string &to);

  EsphomeRadio radio_;
  IdfMillis clock_;
  IdfRNG rng_;
  IdfRTC rtc_;
  HashTables tables_;
  StaticPoolPacketManager *pool_{nullptr};
  EsphomeMesh *mesh_{nullptr};

  std::string node_name_;
  Role role_{ROLE_CLIENT};
  bool has_position_{false};
  double lat_{0};
  double lon_{0};
  std::vector<uint8_t> config_key_;
  uint32_t advert_interval_ms_{0};
  float airtime_factor_{1.0f};
  struct ChannelConf {
    std::string name;
    std::vector<uint8_t> secret;
  };
  std::vector<ChannelConf> channel_conf_;

  ESPPreferenceObject identity_pref_;
  ESPPreferenceObject contacts_pref_;
  uint32_t contacts_dirty_since_{0};
  uint32_t last_advert_{0};
  bool boot_advert_sent_{false};
  bool clock_warned_{false};

  CallbackManager<void(std::string, std::string, std::string)> message_callback_;
};

// on_message: sender, channel ("" for a direct message), text
class MessageTrigger : public Trigger<std::string, std::string, std::string> {
 public:
  explicit MessageTrigger(MeshCoreComponent *parent) {
    parent->add_on_message_callback(
        [this](std::string sender, std::string channel, std::string text) { this->trigger(sender, channel, text); });
  }
};

// ---------------------------------------------------------------- actions

template<typename... Ts> class SendMessageAction : public Action<Ts...>, public Parented<MeshCoreComponent> {
 public:
  TEMPLATABLE_VALUE(std::string, to)
  TEMPLATABLE_VALUE(std::string, channel)
  TEMPLATABLE_VALUE(std::string, text)

  void play(const Ts &...x) override {
    std::string text = this->text_.value(x...);
    std::string to = this->to_.has_value() ? this->to_.value(x...) : "";
    if (!to.empty()) {
      this->parent_->send_direct_message(to, text);
    } else {
      this->parent_->send_channel_message(this->channel_.has_value() ? this->channel_.value(x...) : "", text);
    }
  }
};

template<typename... Ts> class SendAdvertAction : public Action<Ts...>, public Parented<MeshCoreComponent> {
 public:
  TEMPLATABLE_VALUE(bool, flood)
  void play(const Ts &...x) override { this->parent_->send_advert(this->flood_.value(x...)); }
};

}  // namespace meshcore
}  // namespace esphome
