#pragma once

#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/core/preferences.h"
#include "esphome/core/helpers.h"
#include "esphome/components/sx126x/sx126x.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif

#include <Mesh.h>
#include <helpers/BaseSerialInterface.h>
#include <helpers/BaseChatMesh.h>
#include <helpers/ReplyEchoGuard.h>
#include <helpers/StaticPoolPacketManager.h>

#include <cmath>
#include <deque>
#include <string>
#include <vector>

namespace esphome {
namespace meshcore {

// ---------------------------------------------------------------- platform glue for the MeshCore stack

// mesh::Radio on the ESPHome sx126x component; received packets are queued by the sx126x listener.
// With the chip's BUSY pin a send is started without waiting for it (the Dispatcher polls
// isSendComplete()), and isReceiving() tells the Dispatcher to hold a send while a packet comes in,
// as MeshCore's RadioLib SX126x wrapper. Without it, ESPHome's blocking transmit_packet() is used.
class EsphomeRadio : public mesh::Radio, public sx126x::SX126xListener {
 public:
  void set_sx126x(sx126x::SX126x *sx);
  void set_busy_pin(GPIOPin *pin) { this->busy_ = pin; }
  void set_crc(bool crc) { this->crc_ = crc; }
  // SX126x RX boosted gain (register 0x08AC = 0x96, else 0x94 power saving), kept through sleep
  void set_rx_boosted_gain(bool boosted) { this->rx_boosted_ = boosted; }
  uint8_t rx_gain_register() const { return this->rx_gain_reg_; }  // as read back; 0 = not yet set
  void setup();
  void after_configure();  // the chip was set up again (sx126x configure())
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
  void onSendFinished() override;
  bool isInRecvMode() const override { return !this->tx_active_; }
  bool isReceiving() override;
  void loop() override;
  // noise floor, as upstream RadioLibWrapper: the Dispatcher starts a round every 2 s, 64 samples of the
  // instantaneous RSSI while nothing comes in (only those below the floor + 14 dB), averaged, at least -120
  int getNoiseFloor() const override { return this->noise_floor_; }
  void triggerNoiseFloorCalibrate(int threshold) override;
  float getLastRSSI() const override { return this->last_rssi_; }
  float getLastSNR() const override { return this->last_snr_; }

  void on_packet(const std::vector<uint8_t> &packet, float rssi, float snr) override;

  uint32_t rx_count() const { return this->rx_count_; }
  // packets lost to a bad header or CRC (upstream getPacketsRecvErrors): a header seen, no packet delivered
  uint32_t recv_errors() const { return this->recv_errors_; }
  uint32_t bandwidth_hz() const { return this->bw_hz_; }
  uint8_t spreading_factor() const { return this->sf_; }
  uint8_t coding_rate() const { return this->cr_; }
  uint16_t preamble() const { return this->preamble_; }
  uint32_t tx_count() const { return this->tx_count_; }

 protected:
  struct RxPacket {
    std::vector<uint8_t> data;
    float rssi;
    float snr;
  };
  bool wait_busy_();
  bool command_(uint8_t opcode, const uint8_t *data, size_t len);
  bool read_(uint8_t opcode, uint8_t *data, size_t len, uint8_t *status = nullptr);
  uint16_t irq_flags_();
  void clear_irq_(uint16_t flags);
  void set_rx_irq_mask_();
  void set_rx_gain_();
  void sample_noise_floor_();
  void track_rx_errors_();
  bool write_register_(uint16_t reg, const uint8_t *data, size_t len);
  bool read_register_(uint16_t reg, uint8_t *data, size_t len);
  void end_tx_(bool ok);

  sx126x::SX126x *sx126x_{nullptr};
  GPIOPin *busy_{nullptr};
  bool crc_{true};
  std::deque<RxPacket> rx_q_;
  bool send_done_{false};
  bool tx_active_{false};
  uint32_t tx_start_{0};
  uint32_t tx_airtime_{0};
  uint32_t activity_at_{0};  // isReceiving(): when the preamble or header was first seen
  bool header_seen_{false};
  bool mask_pending_{false};
  bool rx_boosted_{false};
  uint8_t rx_gain_reg_{0};
  uint32_t recv_errors_{0};
  uint32_t delivered_{0};           // packets sx126x handed over (on_packet)
  uint32_t header_at_{0};           // when a valid header was seen, 0 = none pending
  uint32_t header_delivered_{0};    // delivered_ at that time
  int16_t noise_floor_{0};
  uint8_t floor_samples_{0};
  int32_t floor_sum_{0};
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
  uint32_t direct_dups() const { return this->direct_dups_; }
  uint32_t flood_dups() const { return this->flood_dups_; }

 protected:
  uint32_t direct_dups_{0};
  uint32_t flood_dups_{0};
  static constexpr int MAX_HASHES = 128 + 32;
  uint8_t hashes_[MAX_HASHES * MAX_HASH_SIZE];
  int next_{0};
};

// ---------------------------------------------------------------- the component

enum Role : uint8_t { ROLE_CLIENT = 0, ROLE_REPEATER = 1 };

class MeshCoreComponent;

// Where companion-protocol frames go: the app connection (TCP now, BLE later)
class FrameTransport {
 public:
  virtual bool connected() const = 0;
  virtual void write_frame(const uint8_t *data, size_t len) = 0;
  virtual bool busy() const { return false; }  // true while frames are still waiting to go out
  // reads a complete frame into dest (MAX_FRAME_SIZE + 1 bytes), returns its length or 0
  virtual size_t loop(uint8_t *dest) = 0;
  virtual const char *name() const = 0;
};

#ifdef USE_MESHCORE_BLE
// Companion protocol over BLE, as MeshCore's SerialBLEInterface: Nordic UART service, one frame per
// write / notification, bonding with a static PIN (passkey entry on the phone). NimBLE host.
class BleTransport : public FrameTransport {
 public:
  BleTransport(const std::string &name, uint32_t pin) : name_(name), pin_(pin) {}
  void setup();
  size_t loop(uint8_t *dest) override;
  bool connected() const override;
  void write_frame(const uint8_t *data, size_t len) override;
  bool busy() const override;
  const char *name() const override { return "BLE"; }
  uint32_t pin() const { return this->pin_; }
  const std::string &device_name() const { return this->name_; }

 protected:
  std::string name_;
  uint32_t pin_;
};
#endif

// Companion protocol over TCP, framed as in MeshCore's SerialWifiInterface:
// app -> node '<' len_lo len_hi data, node -> app '>' len_lo len_hi data. One client; a new one replaces it.
class TcpTransport : public FrameTransport {
 public:
  explicit TcpTransport(uint16_t port) : port_(port) {}
  void setup();  // opens the listening socket; loop() calls it once the network is up
  size_t loop(uint8_t *dest) override;
  bool connected() const override { return this->client_fd_ >= 0; }
  void write_frame(const uint8_t *data, size_t len) override;
  bool busy() const override { return this->tx_.size() > 2048; }
  const char *name() const override { return "TCP"; }
  uint16_t port() const { return this->port_; }

 protected:
  void close_client_(const char *why);
  void flush_();
  uint16_t port_;
  int listen_fd_{-1};
  int client_fd_{-1};
  uint32_t last_rx_{0};
  uint32_t last_listen_try_{0};
  std::vector<uint8_t> rx_;
  std::vector<uint8_t> tx_;
};

// Flood scope (upstream TransportKey): a region's 16-byte key; flood packets in the scope carry a 2-byte
// transport code (HMAC of the packet with the key) that repeaters match against their regions
struct ScopeKey {
  uint8_t key[16]{};
  bool is_null() const;
  uint16_t code_for(const mesh::Packet *pkt) const;
  static ScopeKey for_region(const char *name);  // public "#name" region: SHA-256 of "#name"
};

// a repeater region (upstream RegionMap entry): flood packets scoped to it are forwarded unless deny_flood
struct Region {
  char name[31];  // without '#'
  ScopeKey key;
  bool deny_flood;
};

// BaseChatMesh with the callbacks routed back to the ESPHome component, and the companion protocol
// (examples/companion_radio in MeshCore) that the MeshCore apps speak
class EsphomeMesh : public BaseChatMesh {
 public:
  EsphomeMesh(MeshCoreComponent *parent, mesh::Radio &radio, mesh::MillisecondClock &ms, mesh::RNG &rng,
              mesh::RTCClock &rtc, mesh::PacketManager &mgr, mesh::MeshTables &tables)
      : BaseChatMesh(radio, ms, rng, rtc, mgr, tables), parent_(parent) {
    for (auto &c : this->acl_)
      c.permissions = 0xFF;
  }

  mesh::LocalIdentity &identity() { return this->self_id; }
  void begin_mesh() { BaseChatMesh::begin(); }
  mesh::Packet *create_advert(uint8_t type, const char *name, bool with_pos, double lat, double lon);
  // own flood packets (adverts): in the default scope, if any
  void send_flood(mesh::Packet *pkt, uint32_t delay = 0) { this->flood_scoped_(this->default_scope_, pkt, delay); }
  // bytes per repeater hash in the paths of flood packets this node starts (1..3), as upstream path_hash_mode + 1
  void set_path_hash_size(uint8_t size) { this->path_hash_size_ = size; }
  uint8_t path_hash_size() const { return this->path_hash_size_; }
  void sendFloodScoped(const ContactInfo &recipient, mesh::Packet *pkt, uint32_t delay_millis = 0) override {
    this->flood_app_scope_(pkt, delay_millis);
  }
  void sendFloodScoped(const mesh::GroupChannel &channel, mesh::Packet *pkt, uint32_t delay_millis = 0) override {
    this->flood_app_scope_(pkt, delay_millis);
  }
  // regions (repeater): set from YAML; without any, every flood packet is forwarded
  void add_region(const char *name, bool flood);
  void set_unscoped_flood(bool allow) { this->unscoped_flood_ = allow; }
  bool regions_enabled() const { return !this->regions_.empty(); }
  int queue_len() const { return this->_mgr->getOutboundTotal(); }
  // default flood scope (name without '#', "" = none)
  void set_default_scope(const std::string &name, const ScopeKey &key) {
    this->default_scope_name_ = name;
    this->default_scope_ = key;
  }
  const std::string &default_scope_name() const { return this->default_scope_name_; }
  const ScopeKey &default_scope() const { return this->default_scope_; }
  void send_zero_hop(mesh::Packet *pkt, uint32_t delay = 0) { this->sendZeroHop(pkt, delay); }
  void track_ack(uint32_t ack, ContactInfo *contact);

  // companion protocol
  void set_transport(FrameTransport *t) { this->transport_ = t; }
  void set_ble_pin(uint32_t pin) { this->ble_pin_ = pin; }
  // telemetry permissions, as the companion's: (env << 4) | (location << 2) | base; 0 deny, 1 favourites, 2 all
  void set_telemetry_modes(uint8_t modes) { this->telemetry_modes_ = modes; }
  void handle_frame(uint8_t *frame, size_t len);  // frame has room for a terminating 0
  void companion_loop();
  void app_disconnected() { this->iter_started_ = false; }

 protected:
  float getAirtimeBudgetFactor() const override;
  mesh::DispatcherAction onRecvPacket(mesh::Packet *pkt) override;
  bool allowPacketForward(const mesh::Packet *packet) override;
  void logRxRaw(float snr, float rssi, const uint8_t raw[], int len) override;
  void logRx(mesh::Packet *packet, int len, float score) override;
  void logTx(mesh::Packet *packet, int len) override;
  void logTxFail(mesh::Packet *packet, int len) override;

  bool isAutoAddEnabled() const override { return (this->manual_add_contacts_ & 1) == 0; }
  bool shouldAutoAddContactType(uint8_t type) const override;
  bool shouldOverwriteWhenFull() const override { return (this->autoadd_config_ & 0x01) != 0; }
  uint8_t getAutoAddMaxHops() const override { return this->autoadd_max_hops_; }
  void onContactOverwrite(const uint8_t *pub_key) override;
  void onContactsFull() override;
  void onDiscoveredContact(ContactInfo &contact, bool is_new, uint8_t path_len, const uint8_t *path) override;
  ContactInfo *processAck(const uint8_t *data) override;
  void onContactPathUpdated(const ContactInfo &contact) override;
  void onMessageRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                     const char *text) override;
  void onCommandDataRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                         const char *text) override;
  void onCLICommandRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp, const char *text,
                        char *reply) override;
  void onSignedMessageRecv(const ContactInfo &contact, mesh::Packet *pkt, uint32_t sender_timestamp,
                           const uint8_t *sender_prefix, const char *text) override;
  uint32_t calcFloodTimeoutMillisFor(uint32_t pkt_airtime_millis) const override;
  uint32_t calcDirectTimeoutMillisFor(uint32_t pkt_airtime_millis, uint8_t path_len) const override;
  void onSendTimeout() override;
  void onChannelMessageRecv(const mesh::GroupChannel &channel, mesh::Packet *pkt, uint32_t timestamp,
                            const char *text) override;
  void onChannelDataRecv(const mesh::GroupChannel &channel, mesh::Packet *pkt, uint16_t data_type,
                         const uint8_t *data, size_t data_len) override;
  uint8_t onContactRequest(const ContactInfo &contact, uint32_t sender_timestamp, const uint8_t *data, uint8_t len,
                           uint8_t *reply) override;
  void onContactResponse(const ContactInfo &contact, const uint8_t *data, uint8_t len) override;
  bool onContactPathRecv(ContactInfo &from, uint8_t *in_path, uint8_t in_path_len, uint8_t *out_path,
                         uint8_t out_path_len, uint8_t extra_type, uint8_t *extra, uint8_t extra_len) override;
  void onTraceRecv(mesh::Packet *packet, uint32_t tag, uint32_t auth_code, uint8_t flags, const uint8_t *path_snrs,
                   const uint8_t *path_hashes, uint8_t path_len) override;
  void onRawDataRecv(mesh::Packet *packet) override;
  void onControlDataRecv(mesh::Packet *packet) override;

  // repeater server (login, ACL, status/telemetry/neighbour requests, admin CLI): repeater_server.cpp
  int searchPeersByHash(const uint8_t *hash) override;
  void getPeerSharedSecret(uint8_t *dest_secret, int peer_idx) override;
  void onPeerDataRecv(mesh::Packet *packet, uint8_t type, int sender_idx, const uint8_t *secret, uint8_t *data,
                      size_t len) override;
  bool onPeerPathRecv(mesh::Packet *packet, int sender_idx, const uint8_t *secret, uint8_t *path, uint8_t path_len,
                      uint8_t extra_type, uint8_t *extra, uint8_t extra_len) override;
  void onAnonDataRecv(mesh::Packet *packet, const uint8_t *secret, const mesh::Identity &sender, uint8_t *data,
                      size_t len) override;
  void onAdvertRecv(mesh::Packet *packet, const mesh::Identity &id, uint32_t timestamp, const uint8_t *app_data,
                    size_t app_data_len) override;

  struct AclClient {
    mesh::Identity id;
    uint8_t permissions;  // PERM_ACL_* in the low 2 bits, 0xFF = free slot
    uint8_t out_path_len;
    uint8_t out_path[MAX_PATH_SIZE];
    uint8_t shared_secret[PUB_KEY_SIZE];
    uint32_t last_timestamp;      // by their clock: logins and CLI text
    uint32_t last_req_timestamp;  // by their clock: requests
    uint32_t last_activity;       // by ours
    bool shared_login;            // logged in with the guest or read-only password
    bool is_admin() const { return (this->permissions & 3) == 3; }
  };
  struct Neighbour {
    mesh::Identity id;
    uint32_t advert_timestamp;
    uint32_t heard_timestamp;
    int8_t snr;  // x4
  };
  static constexpr int ACL_SIZE = 16;
  static constexpr int NEIGHBOURS_SIZE = 16;
  bool server_enabled_() const;
  AclClient *acl_find_(const uint8_t *pub_key);
  AclClient *acl_put_(const mesh::Identity &id, bool shared_login);
  uint8_t handle_login_(const mesh::Identity &sender, const uint8_t *secret, uint32_t ts, const char *password,
                        bool is_flood);
  int handle_request_(AclClient *client, uint32_t ts, const uint8_t *payload, size_t len);
  void handle_admin_cli_(const char *cmd, char *reply, size_t size);
  void put_neighbour_(const mesh::Identity &id, uint32_t advert_timestamp, float snr);
  void repeater_control_(mesh::Packet *packet);
  void send_discover_req_();
  uint32_t discover_tag_{0};
  unsigned long discover_until_{0};
  uint32_t discover_window_{0};
  uint8_t discover_answers_{0};
  void server_reply_(AclClient *client, const uint8_t *secret, mesh::Packet *req, const uint8_t *data, size_t len,
                     uint8_t payload_type, uint32_t delay);
  AclClient acl_[ACL_SIZE];
  int chat_peer_for_secret_(const uint8_t *secret, int total);
  int acl_matches_[MAX_SEARCH_RESULTS];
  int acl_count_{0};
  int peer_total_{0};
  Neighbour neighbours_[NEIGHBOURS_SIZE]{};
  uint8_t reply_[MAX_PACKET_PAYLOAD];
  uint8_t path_hash_size_{1};
  ReplyEchoGuard reply_echo_;

  // flood scopes and regions: regions.cpp
  void flood_scoped_(const ScopeKey &scope, mesh::Packet *pkt, uint32_t delay);
  void flood_app_scope_(mesh::Packet *pkt, uint32_t delay);  // the app's scope override, else the default
  void flood_reply_(mesh::Packet *pkt, uint32_t delay);      // in the scope of the packet being answered
  int region_export_(char *dest, size_t size, bool allowed_only) const;
  uint8_t handle_anon_query_(const mesh::Identity &sender, uint32_t ts, uint8_t type, const uint8_t *data,
                             size_t len);
  static constexpr int RECV_REGION_NONE = -2, RECV_REGION_WILDCARD = -1;
  std::vector<Region> regions_;
  bool unscoped_flood_{true};
  int recv_region_{RECV_REGION_NONE};  // region of the packet being handled (index, or the constants above)
  std::string default_scope_name_;
  ScopeKey default_scope_;
  ScopeKey send_scope_;   // the app's scope override (CMD_SET_FLOOD_SCOPE_KEY)
  bool send_unscoped_{false};
  uint8_t reply_path_len_{0xFF};  // return path supplied in an anonymous query
  uint8_t reply_path_[MAX_PATH_SIZE];
  uint32_t anon_window_{0};
  uint8_t anon_answers_{0};  // our last CLI replies, refused if they come back as commands

  // companion helpers
  bool app_connected_() const { return this->transport_ != nullptr && this->transport_->connected(); }
  bool app_busy_() const { return this->transport_ != nullptr && this->transport_->busy(); }
  void write_(const uint8_t *data, size_t len) {
    if (this->transport_ != nullptr)
      this->transport_->write_frame(data, len);
  }
  void handle_cli_(const char *cmd, char *reply, size_t size);
  void write_ok_();
  void write_err_(uint8_t code);
  void write_contact_(uint8_t code, const ContactInfo &contact);
  void write_sent_(int result, uint32_t tag, uint32_t est_timeout);
  void queue_frame_(const uint8_t *frame, size_t len);
  void queue_contact_msg_(const ContactInfo &from, uint8_t txt_type, mesh::Packet *pkt, uint32_t ts,
                          const uint8_t *extra, int extra_len, const char *text);
  void update_contact_from_frame_(ContactInfo &c, uint32_t &last_mod, const uint8_t *frame, size_t len);
  void clear_pending_() {
    this->pending_login_ = this->pending_status_ = this->pending_telemetry_ = this->pending_req_ =
        this->pending_discovery_ = 0;
  }

  MeshCoreComponent *parent_;
  FrameTransport *transport_{nullptr};
  uint8_t out_[MAX_FRAME_SIZE + 4];

  uint8_t app_ver_{0};
  struct QueuedFrame {
    uint8_t len;
    bool channel;
    uint8_t buf[MAX_FRAME_SIZE];
  };
  std::deque<QueuedFrame> offline_q_;
  struct ExpectedAck {
    uint32_t ack;
    uint32_t sent;
    ContactInfo *contact;
  };
  static constexpr int ACK_TABLE_SIZE = 8;
  ExpectedAck acks_[ACK_TABLE_SIZE]{};
  int next_ack_{0};
  bool iter_started_{false};
  ContactsIterator iter_{0};
  uint32_t iter_since_{0};
  uint32_t iter_most_recent_{0};
  uint32_t pending_login_{0}, pending_status_{0}, pending_telemetry_{0}, pending_req_{0}, pending_discovery_{0};
  std::vector<uint8_t> sign_data_;
  bool signing_{false};
  struct AdvertPath {
    uint8_t prefix[7];
    char name[32];
    uint32_t recv_timestamp;
    uint8_t path_len;
    uint8_t path[MAX_PATH_SIZE];
  };
  static constexpr int ADVERT_PATHS = 16;
  AdvertPath advert_paths_[ADVERT_PATHS]{};
  // app settings kept while running (the YAML stays the source for the radio and identity)
  uint8_t manual_add_contacts_{0};
  uint8_t autoadd_config_{0};
  uint8_t autoadd_max_hops_{0};
  uint8_t multi_acks_{0};
  uint8_t telemetry_modes_{0};
  float rx_delay_base_{0};
  uint32_t ble_pin_{0};
};

class MeshCoreComponent : public Component {
 public:
  float get_setup_priority() const override { return setup_priority::DATA; }
  void setup() override;
  void loop() override;
  void dump_config() override;

  void set_radio_busy_pin(GPIOPin *pin) { this->radio_.set_busy_pin(pin); }
  void set_radio_crc(bool crc) { this->radio_.set_crc(crc); }
  void set_rx_boosted_gain(bool boosted) { this->radio_.set_rx_boosted_gain(boosted); }
  void set_radio(sx126x::SX126x *sx) {
    this->sx126x_ = sx;
    this->radio_.set_sx126x(sx);
  }
  void set_lora_params(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint16_t preamble) {
    this->radio_.set_lora_params(sf, bw_hz, cr, preamble);
    this->yaml_sf_ = sf;
    this->yaml_bw_hz_ = bw_hz;
    this->yaml_cr_ = cr;
  }
  // client: forward other nodes' packets (YAML client_repeat; on any frequency)
  void set_client_repeat(bool en) { this->yaml_repeat_ = this->repeat_ = en; }
  void set_node_name(const std::string &name) { this->node_name_ = name; }
  void set_role(Role role) { this->role_ = role; }
  void set_position(double lat, double lon) {  // from YAML
    this->lat_ = this->yaml_lat_ = lat;
    this->lon_ = this->yaml_lon_ = lon;
    this->has_position_ = this->yaml_has_position_ = true;
  }
  // from the app: kept in NVS and preferred over YAML; (0, 0) goes back to the YAML position
  void set_app_position(int32_t lat_e6, int32_t lon_e6);
  uint8_t advert_loc_policy() const { return this->advert_loc_policy_; }
  void set_advert_loc_policy(uint8_t policy);
  void set_private_key(const std::vector<uint8_t> &key) { this->config_key_ = key; }
  void set_advert_interval(uint32_t ms) { this->advert_interval_ms_ = ms; }
  void set_airtime_factor(float f) { this->airtime_factor_ = f; }
  void set_build_time(uint32_t t) { this->rtc_.set_base(t); }
  void set_telemetry_modes(uint8_t modes) { this->telemetry_modes_ = modes; }
  // from the app: kept in NVS and preferred over the YAML telemetry_* options
  void set_app_telemetry_modes(uint8_t modes);
  // path hash size: YAML default, the app's choice kept in NVS
  void set_path_hash_size(uint8_t size) { this->yaml_path_hash_size_ = size; }
  void set_app_path_hash_size(uint8_t size);
  uint8_t path_hash_size() const;
  void set_radio_info(uint32_t freq_hz, int8_t tx_power) {
    this->freq_hz_ = this->yaml_freq_hz_ = freq_hz;
    this->tx_power_ = tx_power;
  }
  void set_passwords(const std::string &admin, const std::string &guest, bool guest_enabled,
                     const std::string &readonly) {
    this->admin_password_ = admin;
    this->guest_password_ = guest;
    this->guest_enabled_ = guest_enabled;
    this->readonly_password_ = readonly;
  }
  const std::string &readonly_password() const { return this->readonly_password_; }
  void set_owner_info(const std::string &info) { this->owner_info_ = info; }
  const std::string &owner_info() const { return this->owner_info_; }
  // forwarding limits (upstream loop.detect 0 off .. 3 strict, flood.max / .unscoped / .advert)
  void set_loop_detect(uint8_t mode) { this->loop_detect_ = mode; }
  uint8_t loop_detect() const { return this->loop_detect_; }
  void set_flood_max(uint8_t any, uint8_t unscoped, uint8_t advert) {
    this->flood_max_ = any;
    this->flood_max_unscoped_ = unscoped;
    this->flood_max_advert_ = advert;
  }
  uint8_t flood_max() const { return this->flood_max_; }
  uint8_t flood_max_unscoped() const { return this->flood_max_unscoped_; }
  uint8_t flood_max_advert() const { return this->flood_max_advert_; }
  // regions (repeater) and the default flood scope, from YAML; the app may change the default scope (NVS)
  void add_region(const std::string &name, bool flood) { this->yaml_regions_.emplace_back(name, flood); }
  void set_unscoped_flood(bool allow) { this->unscoped_flood_ = allow; }
  void set_default_scope(const std::string &name) { this->yaml_default_scope_ = name; }
  // from the app: name "" = none; a key of zeros is made from the name
  void set_app_default_scope(const std::string &name, const uint8_t *key);
  const std::string &admin_password() const { return this->admin_password_; }
  const std::string &guest_password() const { return this->guest_password_; }
  bool guest_enabled() const { return this->guest_enabled_; }
  uint32_t advert_interval_ms() const { return this->advert_interval_ms_; }
  void set_tcp_port(uint16_t port) { this->transports_.push_back(this->tcp_ = new TcpTransport(port)); }
#ifdef USE_MESHCORE_BLE
  const std::string &ble_name() const { static const std::string none; return this->ble_ ? this->ble_->device_name() : none; }
  void set_ble(const std::string &name, uint32_t pin) {
    this->transports_.push_back(this->ble_ = new BleTransport(name, pin));
  }
#endif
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
  // contacts are written to NVS after a short delay for new/removed contacts and path changes, and
  // lazily (minutes) for a refreshed advert of a known one, to spare the flash
  void contacts_changed(bool lazy = false) {
    uint32_t at = millis() + (lazy ? 300000 : 15000);
    if (!this->contacts_dirty_ || (int32_t) (at - this->contacts_save_at_) < 0)
      this->contacts_save_at_ = at;
    this->contacts_dirty_ = true;
  }
  Role role() const { return this->role_; }
  float airtime_factor() const { return this->airtime_factor_; }
  void set_airtime_factor_runtime(float f) { this->airtime_factor_ = f; }

  // for the companion protocol
  const std::string &node_name() const { return this->node_name_; }
  void set_node_name_runtime(const std::string &name) { this->node_name_ = name; }
  bool has_position() const { return this->has_position_; }
  double latitude() const { return this->lat_; }
  double longitude() const { return this->lon_; }
  uint32_t freq_hz() const { return this->freq_hz_; }
  bool forwards() const { return this->role_ == ROLE_REPEATER || this->repeat_; }
  bool client_repeat() const { return this->repeat_; }
  bool yaml_client_repeat() const { return this->yaml_repeat_; }
  uint32_t yaml_freq_khz() const { return this->yaml_freq_hz_ / 1000; }
  static bool repeat_freq_allowed(uint32_t freq_khz);  // upstream's client repeat frequencies
  // from the app: radio and client repeat, kept in NVS over the YAML ones; false if not allowed
  bool set_app_radio(uint32_t freq_khz, uint32_t bw_hz, uint8_t sf, uint8_t cr, bool repeat);
  int8_t tx_power() const { return this->tx_power_; }
  const EsphomeRadio &radio() const { return this->radio_; }
  const HashTables &tables() const { return this->tables_; }
  void reset_contacts_storage();
  // channels: YAML ones are fixed in the first slots, slots after them can be set from the app (NVS)
  int yaml_channel_count() const { return this->channel_conf_.size(); }
  void channels_changed() { this->channels_save_at_ = millis() + 2000; this->channels_dirty_ = true; }
#ifdef USE_SENSOR
  // the last valid reading is kept: an ADC2 pin cannot be read while Wi-Fi is on
  // sensor platform: radio and mesh statistics, as the repeater status, published every interval
  enum StatSensor : uint8_t {
    STAT_NOISE_FLOOR,
    STAT_LAST_RSSI,
    STAT_LAST_SNR,
    STAT_PACKETS_RECEIVED,
    STAT_PACKETS_SENT,
    STAT_RECV_ERRORS,
    STAT_FLOOD_DUPS,
    STAT_DIRECT_DUPS,
    STAT_TX_AIRTIME,
    STAT_RX_AIRTIME,
    STAT_TX_QUEUE,
    STAT_COUNT,
  };
  void set_stat_sensor(uint8_t stat, sensor::Sensor *s) { this->stat_sensors_[stat] = s; }
  void set_sensor_interval(uint32_t interval_ms) { this->sensor_interval_ms_ = interval_ms; }
  void set_battery_sensor(sensor::Sensor *s) {
    s->add_on_state_callback([this](float v) {
      if (!std::isnan(v))
        this->battery_mv_ = (uint16_t) std::lround(v * 1000.0f);
    });
  }
#endif
#ifdef USE_SENSOR
  // ESPHome sensors in telemetry, Cayenne LPP (type, channel 2..), for the environment permission
  void add_telemetry_sensor(sensor::Sensor *s, uint8_t lpp_type, uint8_t channel) {
    this->telemetry_sensors_.push_back({s, lpp_type, channel});
  }
#endif
  // Cayenne LPP telemetry as upstream: channel 1 battery voltage (and position), then the sensors;
  // returns the length written into buf
  size_t build_telemetry(uint8_t *buf, size_t size, bool location, bool environment);
  // with external_power and no battery reading, report a full Li-ion cell (the protocol has no "mains" flag)
  uint16_t battery_millivolts() const {
    return this->battery_mv_ != 0 || !this->external_power_ ? this->battery_mv_ : 4200;
  }
  void set_external_power(bool on) { this->external_power_ = on; }
  void set_private_key_export(bool on) { this->private_key_export_ = on; }
  bool private_key_export() const { return this->private_key_export_; }
#ifdef USE_WIFI
  bool wifi_enabled() const;
  void set_wifi_enabled(bool on);
#endif

  std::string public_key_hex() const;

 protected:
  void load_identity_();
  void load_contacts_();
  void load_channels_();
  void save_channels_();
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
  bool yaml_has_position_{false};
  double yaml_lat_{0};
  double yaml_lon_{0};
  uint8_t advert_loc_policy_{1};  // 0: adverts without position, 1: with it (app setting)
  ESPPreferenceObject position_pref_;
  ESPPreferenceObject telemetry_pref_;
  ESPPreferenceObject path_hash_pref_;
  uint8_t yaml_path_hash_size_{1};
  void load_position_();
  void load_radio_();
  bool apply_radio_(uint32_t freq_hz, uint32_t bw_hz, uint8_t sf, uint8_t cr);
  void save_position_();
  bool app_position_{false};
  int32_t app_lat_e6_{0};
  int32_t app_lon_e6_{0};
  double lat_{0};
  double lon_{0};
  std::vector<uint8_t> config_key_;
  uint32_t advert_interval_ms_{0};
  float airtime_factor_{1.0f};
  uint32_t freq_hz_{869618000};
  uint32_t yaml_freq_hz_{869618000};
  uint32_t yaml_bw_hz_{62500};
  uint8_t yaml_sf_{8};
  uint8_t yaml_cr_{5};
  bool yaml_repeat_{false};
  bool repeat_{false};
  sx126x::SX126x *sx126x_{nullptr};
  ESPPreferenceObject radio_pref_;
  uint8_t telemetry_modes_{2};  // battery to everyone, location to no one
  std::string admin_password_;
  std::string guest_password_;
  std::string readonly_password_;
  std::string owner_info_;
  uint8_t loop_detect_{1};
  uint8_t flood_max_{64};
  uint8_t flood_max_unscoped_{64};
  uint8_t flood_max_advert_{8};
  std::vector<std::pair<std::string, bool>> yaml_regions_;
  bool unscoped_flood_{true};
  std::string yaml_default_scope_;
  ESPPreferenceObject scope_pref_;
  bool guest_enabled_{false};
  int8_t tx_power_{22};
  TcpTransport *tcp_{nullptr};
#ifdef USE_MESHCORE_BLE
  BleTransport *ble_{nullptr};
#endif
  std::vector<FrameTransport *> transports_;
  FrameTransport *active_{nullptr};
  uint16_t battery_mv_{0};
  bool external_power_{false};
  bool private_key_export_{false};
#ifdef USE_SENSOR
  struct TelemetrySensor {
    sensor::Sensor *sensor;
    uint8_t lpp_type;
    uint8_t channel;
  };
  std::vector<TelemetrySensor> telemetry_sensors_;
#endif
#ifdef USE_WIFI
  ESPPreferenceObject wifi_pref_;
  bool wifi_restored_{false};
#endif
  uint8_t frame_buf_[MAX_FRAME_SIZE + 4];
  struct ChannelConf {
    std::string name;
    std::vector<uint8_t> secret;
  };
  std::vector<ChannelConf> channel_conf_;

  ESPPreferenceObject identity_pref_;
  ESPPreferenceObject contacts_pref_;
  bool contacts_dirty_{false};
  bool channels_dirty_{false};
  uint32_t channels_save_at_{0};
  ESPPreferenceObject channels_pref_;
  uint32_t contacts_save_at_{0};
  uint32_t last_advert_{0};
  void publish_stats_();
  sensor::Sensor *stat_sensors_[STAT_COUNT]{};
  uint32_t sensor_interval_ms_{60000};
  uint32_t last_sensor_publish_{0};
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
