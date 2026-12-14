#include "meshcore.h"

#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#include <helpers/AdvertDataHelpers.h>
#include <helpers/TxtDataHelpers.h>

#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif

#include <esp_random.h>
#include <esp_heap_caps.h>
#include <new>
#include <cmath>
#include <ctime>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore";

static constexpr uint32_t MIN_VALID_TIME = 1700000000;  // 2023-11: anything earlier means "system clock not set"
static constexpr size_t RX_QUEUE_MAX = 8;
static constexpr uint32_t BOOT_ADVERT_DELAY_MS = 15000;
static constexpr uint32_t IDENTITY_MAGIC = 0x4D434944;  // "MCID"
static constexpr uint16_t CONTACTS_VERSION = 1;

// ---------------------------------------------------------------- radio

void EsphomeRadio::set_sx126x(sx126x::SX126x *sx) {
  this->sx126x_ = sx;
  sx->register_listener(this);
}

void EsphomeRadio::on_packet(const std::vector<uint8_t> &packet, float rssi, float snr) {
  if (this->rx_q_.size() >= RX_QUEUE_MAX) {
    ESP_LOGW(TAG, "RX queue full, dropping a packet");
    this->rx_q_.pop_front();
  }
  this->rx_q_.push_back({packet, rssi, snr});
  this->delivered_++;
}

int EsphomeRadio::recvRaw(uint8_t *bytes, int sz) {
  if (this->rx_q_.empty())
    return 0;
  RxPacket p = std::move(this->rx_q_.front());
  this->rx_q_.pop_front();
  this->last_rssi_ = p.rssi;
  this->last_snr_ = p.snr;
  this->rx_count_++;
  int len = std::min<int>(sz, p.data.size());
  memcpy(bytes, p.data.data(), len);
  return len;
}

// LoRa time on air (Semtech AN1200.13): explicit header, CRC on
uint32_t EsphomeRadio::getEstAirtimeFor(int len_bytes) {
  double tsym = std::pow(2.0, this->sf_) / this->bw_hz_ * 1000.0;  // ms
  int de = tsym > 16.0 ? 1 : 0;                                    // low data rate optimisation
  double tpre = (this->preamble_ + 4.25) * tsym;
  double num = 8.0 * len_bytes - 4.0 * this->sf_ + 28 + 16;
  double den = 4.0 * (this->sf_ - 2 * de);
  double nsym = 8 + std::max(std::ceil(num / den) * this->cr_, 0.0);
  return (uint32_t) std::lround(tpre + nsym * tsym);
}

// as RadioLibWrapper::packetScoreInt
float EsphomeRadio::packetScore(float snr, int packet_len) {
  static const float SNR_THRESHOLD[] = {-7.5f, -10.0f, -12.5f, -15.0f, -17.5f, -20.0f};  // SF7..SF12
  if (this->sf_ < 7 || this->sf_ > 12)
    return 0.0f;
  float threshold = SNR_THRESHOLD[this->sf_ - 7];
  if (snr < threshold)
    return 0.0f;
  float rate = (snr - threshold) / 10.0f;
  float collision = 1.0f - (packet_len / 256.0f);
  return std::max(0.0f, std::min(1.0f, rate * collision));
}

// SX126x commands and IRQ bits (datasheet; as ESPHome's sx126x_reg.h)
static constexpr uint8_t OP_GET_STATUS = 0xC0;
static constexpr uint8_t OP_WRITE_BUFFER = 0x0E;
static constexpr uint8_t OP_SET_PACKET_PARAMS = 0x8C;
static constexpr uint8_t OP_SET_DIO_IRQ_PARAMS = 0x08;
static constexpr uint8_t OP_GET_IRQ_STATUS = 0x12;
static constexpr uint8_t OP_CLR_IRQ_STATUS = 0x02;
static constexpr uint8_t OP_WRITE_REGISTER = 0x0D;
static constexpr uint8_t OP_READ_REGISTER = 0x1D;
static constexpr uint8_t OP_GET_RSSI_INST = 0x15;
static constexpr uint8_t NOISE_FLOOR_SAMPLES = 64;
static constexpr int NOISE_SAMPLING_THRESHOLD = 14;  // dB above the floor
static constexpr uint16_t REG_RX_GAIN = 0x08AC;
static constexpr uint16_t REG_RETENTION_LIST = 0x029F;  // count, then up to 4 register addresses
static constexpr uint8_t RX_GAIN_BOOSTED = 0x96, RX_GAIN_POWER_SAVING = 0x94;
static constexpr uint16_t IRQ_RX_DONE = 0x0002, IRQ_PREAMBLE = 0x0004, IRQ_SYNC_WORD = 0x0008,
                          IRQ_HEADER_VALID = 0x0010, IRQ_HEADER_ERR = 0x0020, IRQ_CRC_ERR = 0x0040,
                          IRQ_TIMEOUT = 0x0200;
static constexpr uint8_t CHIP_MODE_TX = 6;
static constexpr uint32_t BUSY_TIMEOUT_MS = 20;
static constexpr uint32_t TX_TIMEOUT_MIN_MS = 500;

void EsphomeRadio::setup() {
  if (this->busy_ == nullptr)
    return;
  this->busy_->setup();
  this->after_configure();
}

void EsphomeRadio::after_configure() {
  this->tx_active_ = false;
  this->activity_at_ = 0;
  this->header_seen_ = false;
  this->header_at_ = 0;
  this->mask_pending_ = this->busy_ != nullptr;  // once sx126x has set the chip up (it starts after us)
}

bool EsphomeRadio::wait_busy_() {
  uint32_t start = millis();
  while (this->busy_->digital_read()) {
    if (millis() - start > BUSY_TIMEOUT_MS) {
      ESP_LOGW(TAG, "Radio busy for over %" PRIu32 " ms", BUSY_TIMEOUT_MS);
      return false;
    }
  }
  return true;
}

// one SPI transaction as sx126x's write_opcode_(): opcode, then the parameters
bool EsphomeRadio::command_(uint8_t opcode, const uint8_t *data, size_t len) {
  this->sx126x_->enable();
  bool ok = this->wait_busy_();
  if (ok) {
    this->sx126x_->transfer_byte(opcode);
    for (size_t i = 0; i < len; i++)
      this->sx126x_->transfer_byte(data[i]);
  }
  this->sx126x_->disable();
  delayMicroseconds(1);
  return ok;
}

// as sx126x's read_opcode_(): opcode, a status byte, then the data
bool EsphomeRadio::read_(uint8_t opcode, uint8_t *data, size_t len, uint8_t *status) {
  this->sx126x_->enable();
  bool ok = this->wait_busy_();
  if (ok) {
    this->sx126x_->transfer_byte(opcode);
    uint8_t st = this->sx126x_->transfer_byte(0x00);
    if (status != nullptr)
      *status = st;
    for (size_t i = 0; i < len; i++)
      data[i] = this->sx126x_->transfer_byte(0x00);
  }
  this->sx126x_->disable();
  return ok;
}

bool EsphomeRadio::write_register_(uint16_t reg, const uint8_t *data, size_t len) {
  uint8_t buf[2 + 8];
  if (len > 8)
    return false;
  buf[0] = reg >> 8;
  buf[1] = reg & 0xFF;
  memcpy(&buf[2], data, len);
  return this->command_(OP_WRITE_REGISTER, buf, 2 + len);
}

// ReadRegister: opcode, address, then a status byte before the data
bool EsphomeRadio::read_register_(uint16_t reg, uint8_t *data, size_t len) {
  this->sx126x_->enable();
  bool ok = this->wait_busy_();
  if (ok) {
    this->sx126x_->transfer_byte(OP_READ_REGISTER);
    this->sx126x_->transfer_byte(reg >> 8);
    this->sx126x_->transfer_byte(reg & 0xFF);
    this->sx126x_->transfer_byte(0x00);
    for (size_t i = 0; i < len; i++)
      data[i] = this->sx126x_->transfer_byte(0x00);
  }
  this->sx126x_->disable();
  return ok;
}

// RX gain, as RadioLib's setRxBoostedGainMode(boosted, persist = true): the register, and its address in
// the chip's retention list so that it survives sleep
void EsphomeRadio::set_rx_gain_() {
  uint8_t gain = this->rx_boosted_ ? RX_GAIN_BOOSTED : RX_GAIN_POWER_SAVING;
  uint8_t retention[3] = {0x01, REG_RX_GAIN >> 8, REG_RX_GAIN & 0xFF};
  uint8_t read = 0;
  this->sx126x_->set_mode_standby(sx126x::STDBY_XOSC);
  bool ok = this->write_register_(REG_RX_GAIN, &gain, 1) &&
            this->write_register_(REG_RETENTION_LIST, retention, sizeof(retention)) &&
            this->read_register_(REG_RX_GAIN, &read, 1);
  this->sx126x_->set_mode_rx();
  if (!ok) {
    ESP_LOGW(TAG, "RX gain not set: radio busy");
    return;
  }
  if (read != this->rx_gain_reg_) {  // log once, and on a change
    if (read == gain) {
      ESP_LOGI(TAG, "RX gain: %s (0x%02X)", this->rx_boosted_ ? "boosted" : "power saving", read);
    } else {
      ESP_LOGW(TAG, "RX gain register reads 0x%02X, wrote 0x%02X", read, gain);
    }
  }
  this->rx_gain_reg_ = read;
}

// sx126x drops a packet with a CRC error without a word: a valid header that is followed by no packet (once
// sx126x has cleared the flags, or after the longest packet's airtime) was a receive error; so is a bad header
void EsphomeRadio::track_rx_errors_() {
  uint16_t irq = this->irq_flags_();
  uint32_t now = millis();
  if (irq & IRQ_HEADER_ERR) {
    this->recv_errors_++;
    this->clear_irq_(IRQ_HEADER_ERR | IRQ_PREAMBLE | IRQ_SYNC_WORD);
    ESP_LOGV(TAG, "Receive error: bad header");
  }
  if (this->header_at_ == 0) {
    if (irq & IRQ_HEADER_VALID) {
      this->header_at_ = now != 0 ? now : 1;
      this->header_delivered_ = this->delivered_;
    }
    return;
  }
  if (this->delivered_ != this->header_delivered_) {
    this->header_at_ = 0;  // the packet arrived
  } else if (!(irq & IRQ_HEADER_VALID) || now - this->header_at_ > this->getEstAirtimeFor(255) + 100) {
    this->header_at_ = 0;
    this->recv_errors_++;
    ESP_LOGV(TAG, "Receive error: header without a packet (CRC)");
  }
}

void EsphomeRadio::triggerNoiseFloorCalibrate(int threshold) {
  if (this->floor_samples_ >= NOISE_FLOOR_SAMPLES) {  // not while a round is still sampling
    this->floor_samples_ = 0;
    this->floor_sum_ = 0;
  }
}

void EsphomeRadio::sample_noise_floor_() {
  if (this->floor_samples_ < NOISE_FLOOR_SAMPLES) {
    if (this->isReceiving())
      return;
    uint8_t raw = 0;
    if (!this->read_(OP_GET_RSSI_INST, &raw, 1))
      return;
    int rssi = -(int) raw / 2;
    if (rssi < this->noise_floor_ + NOISE_SAMPLING_THRESHOLD) {
      this->floor_samples_++;
      this->floor_sum_ += rssi;
    }
  } else if (this->floor_sum_ != 0) {
    this->noise_floor_ = std::max<int32_t>(this->floor_sum_ / NOISE_FLOOR_SAMPLES, -120);
    this->floor_sum_ = 0;
    ESP_LOGV(TAG, "Noise floor %d dBm", this->noise_floor_);
  }
}

uint16_t EsphomeRadio::irq_flags_() {
  uint8_t buf[2] = {0, 0};
  if (!this->read_(OP_GET_IRQ_STATUS, buf, 2))
    return 0;
  return (buf[0] << 8) | buf[1];
}

void EsphomeRadio::clear_irq_(uint16_t flags) {
  uint8_t buf[2] = {(uint8_t) (flags >> 8), (uint8_t) flags};
  this->command_(OP_CLR_IRQ_STATUS, buf, 2);
}

// in receive mode, also latch preamble / header flags (not routed to DIO1) for isReceiving(); DIO1
// keeps signalling only what sx126x's set_mode_rx() routes to it
void EsphomeRadio::set_rx_irq_mask_() {
  uint16_t dio1 = IRQ_RX_DONE | IRQ_TIMEOUT | IRQ_CRC_ERR;
  uint16_t irq = dio1 | IRQ_PREAMBLE | IRQ_SYNC_WORD | IRQ_HEADER_VALID | IRQ_HEADER_ERR;
  uint8_t buf[8] = {(uint8_t) (irq >> 8), (uint8_t) irq, (uint8_t) (dio1 >> 8), (uint8_t) dio1, 0, 0, 0, 0};
  this->command_(OP_SET_DIO_IRQ_PARAMS, buf, 8);
}

// a packet is coming in (preamble or header seen), as MeshCore's CustomSX1262::isReceiving(): the
// Dispatcher then holds its send. Stale flags are cleared after a preamble's / a whole packet's airtime.
bool EsphomeRadio::isReceiving() {
  if (this->busy_ == nullptr || this->tx_active_ || this->mask_pending_)
    return false;
  uint16_t irq = this->irq_flags_();
  uint32_t now = millis();
  const uint16_t activity = IRQ_PREAMBLE | IRQ_SYNC_WORD | IRQ_HEADER_VALID | IRQ_HEADER_ERR;
  if (irq & IRQ_HEADER_ERR) {
    this->recv_errors_++;  // seen here first: track_rx_errors_() won't
    this->clear_irq_(activity);
    this->activity_at_ = 0;
    this->header_seen_ = false;
    return false;
  }
  if (irq & IRQ_HEADER_VALID) {
    if (!this->header_seen_) {
      this->header_seen_ = true;
      this->activity_at_ = now;
      ESP_LOGV(TAG, "Packet coming in");
    }
    if (now - this->activity_at_ > this->getEstAirtimeFor(255)) {
      this->clear_irq_(activity);
      this->activity_at_ = 0;
      this->header_seen_ = false;
      return false;
    }
    return true;
  }
  this->header_seen_ = false;
  if (irq & IRQ_PREAMBLE) {
    if (this->activity_at_ == 0)
      this->activity_at_ = now;
    double tsym = std::pow(2.0, this->sf_) / this->bw_hz_ * 1000.0;  // ms
    if (now - this->activity_at_ > (uint32_t) ((this->preamble_ + 12.25) * tsym) + 10) {
      this->clear_irq_(IRQ_PREAMBLE | IRQ_SYNC_WORD);
      this->activity_at_ = 0;
      return false;
    }
    return true;
  }
  this->activity_at_ = 0;
  return false;
}

bool EsphomeRadio::startSendRaw(const uint8_t *bytes, int len) {
  if (this->sx126x_ == nullptr || len <= 0 || len > 255)
    return false;
  this->header_at_ = 0;  // a send ends any reception
  if (this->busy_ == nullptr || !this->sx126x_->is_ready()) {
    // ESPHome transmits synchronously and returns to receive afterwards
    bool ok = this->sx126x_->transmit_packet(bytes, len) == sx126x::SX126xError::NONE;
    if (ok)
      this->tx_count_++;
    this->send_done_ = ok;
    return ok;
  }
  // a packet received just now and not read yet: let sx126x read it before the buffer is overwritten
  this->sx126x_->loop();
  // as sx126x's transmit_packet(), without waiting for the end
  this->sx126x_->set_mode_standby(sx126x::STDBY_XOSC);
  uint8_t params[6] = {(uint8_t) (this->preamble_ >> 8), (uint8_t) this->preamble_, 0x00 /* explicit header */,
                       (uint8_t) len, (uint8_t) (this->crc_ ? 0x01 : 0x00), 0x00 /* standard IQ */};
  bool ok = this->command_(OP_SET_PACKET_PARAMS, params, sizeof(params));
  if (ok) {
    this->sx126x_->enable();
    ok = this->wait_busy_();
    if (ok) {
      this->sx126x_->transfer_byte(OP_WRITE_BUFFER);
      this->sx126x_->transfer_byte(0x00);
      for (int i = 0; i < len; i++)
        this->sx126x_->transfer_byte(bytes[i]);
    }
    this->sx126x_->disable();
    delayMicroseconds(1);
  }
  if (!ok) {
    this->end_tx_(false);
    return false;
  }
  this->sx126x_->set_mode_tx();
  this->tx_active_ = true;
  this->send_done_ = false;
  this->tx_start_ = millis();
  this->tx_airtime_ = this->getEstAirtimeFor(len);
  return true;
}

// the send is over when the chip has left TX mode (sx126x's own loop takes the TX-done interrupt)
void EsphomeRadio::loop() {
  if (this->mask_pending_ && this->sx126x_ != nullptr && this->sx126x_->is_ready()) {
    this->mask_pending_ = false;
    this->set_rx_gain_();  // in standby, then back to receive
    this->set_rx_irq_mask_();
  }
  if (!this->tx_active_) {
    if (this->busy_ != nullptr && !this->mask_pending_) {
      this->track_rx_errors_();
      this->sample_noise_floor_();
    }
    return;
  }
  uint32_t elapsed = millis() - this->tx_start_;
  if (elapsed + 30 < this->tx_airtime_)
    return;  // not before the expected airtime
  uint8_t status = 0;
  if (this->read_(OP_GET_STATUS, nullptr, 0, &status) && ((status >> 4) & 0x07) != CHIP_MODE_TX) {
    ESP_LOGV(TAG, "TX done in %" PRIu32 " ms (estimate %" PRIu32 " ms)", elapsed, this->tx_airtime_);
    this->end_tx_(true);
  } else if (elapsed > std::max(this->tx_airtime_ * 2, TX_TIMEOUT_MIN_MS)) {
    ESP_LOGW(TAG, "TX not finished after %" PRIu32 " ms", elapsed);
    this->end_tx_(false);
  }
}

// back to receive, as at the end of sx126x's transmit_packet()
void EsphomeRadio::end_tx_(bool ok) {
  this->tx_active_ = false;
  uint8_t params[6] = {(uint8_t) (this->preamble_ >> 8), (uint8_t) this->preamble_, 0x00, 255,
                       (uint8_t) (this->crc_ ? 0x01 : 0x00), 0x00};
  this->clear_irq_(0xFFFF);
  this->command_(OP_SET_PACKET_PARAMS, params, sizeof(params));
  this->sx126x_->set_mode_rx();
  this->set_rx_irq_mask_();
  this->activity_at_ = 0;
  this->header_seen_ = false;
  if (ok)
    this->tx_count_++;
  this->send_done_ = ok;
}

void EsphomeRadio::onSendFinished() {
  this->send_done_ = false;
  if (this->tx_active_) {  // the Dispatcher gave up on this send
    ESP_LOGW(TAG, "TX timed out, back to receive");
    this->end_tx_(false);
    this->send_done_ = false;
  }
}

// ---------------------------------------------------------------- clock, RNG, tables

unsigned long IdfMillis::getMillis() { return millis(); }

void IdfRNG::random(uint8_t *dest, size_t sz) { esp_fill_random(dest, sz); }

bool IdfRTC::system_time_valid() { return ::time(nullptr) >= (time_t) MIN_VALID_TIME; }

uint32_t IdfRTC::getCurrentTime() {
  if (system_time_valid())
    return (uint32_t) ::time(nullptr);
  return (uint32_t) (this->offset_ + millis() / 1000);
}

void IdfRTC::setCurrentTime(uint32_t time) {
  if (system_time_valid())
    return;  // the system clock (ESPHome time) is authoritative
  if ((int64_t) time <= this->offset_ + millis() / 1000)
    return;  // never backwards: peers reject older timestamps
  this->offset_ = (int64_t) time - millis() / 1000;
  ESP_LOGI(TAG, "Clock set from the mesh: %" PRIu32, time);
}

bool HashTables::wasSeen(const mesh::Packet *packet) {
  uint8_t hash[MAX_HASH_SIZE];
  packet->calculatePacketHash(hash);
  for (int i = 0; i < MAX_HASHES; i++) {
    if (memcmp(hash, &this->hashes_[i * MAX_HASH_SIZE], MAX_HASH_SIZE) == 0) {
      if (packet->isRouteDirect()) {
        this->direct_dups_++;
      } else {
        this->flood_dups_++;
      }
      return true;
    }
  }
  return false;
}

void HashTables::markSeen(const mesh::Packet *packet) {
  packet->calculatePacketHash(&this->hashes_[this->next_ * MAX_HASH_SIZE]);
  this->next_ = (this->next_ + 1) % MAX_HASHES;
}

void HashTables::clear(const mesh::Packet *packet) {
  uint8_t hash[MAX_HASH_SIZE];
  packet->calculatePacketHash(hash);
  for (int i = 0; i < MAX_HASHES; i++) {
    if (memcmp(hash, &this->hashes_[i * MAX_HASH_SIZE], MAX_HASH_SIZE) == 0) {
      memset(&this->hashes_[i * MAX_HASH_SIZE], 0, MAX_HASH_SIZE);
      break;
    }
  }
}

// ---------------------------------------------------------------- mesh callbacks

mesh::Packet *EsphomeMesh::create_advert(uint8_t type, const char *name, bool with_pos, double lat, double lon) {
  uint8_t app_data[MAX_ADVERT_DATA_SIZE];
  uint8_t len;
  if (with_pos) {
    AdvertDataBuilder builder(type, name, lat, lon);
    len = builder.encodeTo(app_data);
  } else {
    AdvertDataBuilder builder(type, name);
    len = builder.encodeTo(app_data);
  }
  return this->createAdvert(this->self_id, app_data, len);
}

float EsphomeMesh::getAirtimeBudgetFactor() const { return this->parent_->airtime_factor(); }

bool EsphomeMesh::allowPacketForward(const mesh::Packet *packet) {
  if (!this->parent_->forwards())
    return false;
  // a repeater with regions forwards only the floods of regions it allows (onRecvPacket() found it)
  if (this->parent_->role() == ROLE_REPEATER && this->regions_enabled() && packet->isRouteFlood() &&
      this->recv_region_ == RECV_REGION_NONE) {
    ESP_LOGD(TAG, "Flood not forwarded: %s", packet->getRouteType() == ROUTE_TYPE_FLOOD ? "unscoped floods denied"
                                                                                        : "region unknown or denied");
    return false;
  }
  if (!packet->isRouteFlood())
    return true;
  // hop limits and loop detection, as upstream simple_repeater
  const MeshCoreComponent *p = this->parent_;
  uint8_t hops = packet->getPathHashCount();
  bool unscoped = packet->getRouteType() == ROUTE_TYPE_FLOOD ||
                  (packet->getRouteType() == ROUTE_TYPE_TRANSPORT_FLOOD && packet->transport_codes[0] == 0);
  if (hops >= p->flood_max() || (unscoped && hops >= p->flood_max_unscoped()) ||
      (packet->getPayloadType() == PAYLOAD_TYPE_ADVERT && hops >= p->flood_max_advert())) {
    ESP_LOGD(TAG, "Flood not forwarded: hop limit (%u hops)", hops);
    return false;
  }
  if (p->loop_detect() != 0 && packet->getPathHashSize() <= 3) {
    // how often this node may already be in the path, by hash size 1..3 (minimal, moderate, strict)
    static const uint8_t MAX_LOOPS[3][3] = {{4, 2, 1}, {2, 1, 1}, {1, 1, 1}};
    uint8_t hash_size = packet->getPathHashSize();
    uint8_t seen = 0;
    for (uint8_t i = 0; i < hops; i++) {
      if (this->self_id.isHashMatch(&packet->path[i * hash_size], hash_size))
        seen++;
    }
    if (seen >= MAX_LOOPS[p->loop_detect() - 1][hash_size - 1]) {
      ESP_LOGD(TAG, "Flood not forwarded: loop detected (this node %u times in the path)", seen);
      return false;
    }
  }
  return true;
}

static const char *route_name(const mesh::Packet *p) {
  switch (p->getRouteType()) {
    case ROUTE_TYPE_TRANSPORT_FLOOD:
      return "flood (scoped)";
    case ROUTE_TYPE_FLOOD:
      return "flood";
    case ROUTE_TYPE_TRANSPORT_DIRECT:
      return "direct (scoped)";
    default:
      return "direct";
  }
}

void EsphomeMesh::logRx(mesh::Packet *packet, int len, float score) {
  ESP_LOGD(TAG, "RX len=%d type=%d route=%s path=%d (%dB hashes) snr=%.2f rssi=%.0f score=%.2f", len,
           packet->getPayloadType(), route_name(packet), packet->getPathHashCount(),
           packet->getPathHashSize(), this->_radio->getLastSNR(),
           this->_radio->getLastRSSI(), score);
}

void EsphomeMesh::logTx(mesh::Packet *packet, int len) {
  ESP_LOGD(TAG, "TX len=%d type=%d route=%s path=%d (%dB hashes)", len, packet->getPayloadType(), route_name(packet),
           packet->getPathHashCount(), packet->getPathHashSize());
}

void EsphomeMesh::logTxFail(mesh::Packet *packet, int len) {
  ESP_LOGW(TAG, "TX failed len=%d type=%d", len, packet->getPayloadType());
}

// ---------------------------------------------------------------- component

struct StoredScope {
  uint32_t magic;
  char name[31];
  uint8_t key[16];
};
static constexpr uint32_t SCOPE_MAGIC = 0x4D435343;  // "MCSC"

struct StoredIdentity {
  uint32_t magic;
  uint8_t prv[PRV_KEY_SIZE];
  uint8_t pub[PUB_KEY_SIZE];
} __attribute__((packed));

struct StoredContact {
  uint8_t pub[PUB_KEY_SIZE];
  char name[32];
  uint8_t type;
  uint8_t flags;
  uint8_t out_path_len;
  uint8_t out_path[MAX_PATH_SIZE];
  uint32_t last_advert_timestamp;
  uint32_t lastmod;
  int32_t gps_lat;
  int32_t gps_lon;
} __attribute__((packed));

// channel slots set from the app (after the YAML ones)
struct StoredChannel {
  char name[32];
  uint8_t secret[16];
} __attribute__((packed));

struct StoredChannels {
  uint16_t version;
  uint16_t count;  // MAX_GROUP_CHANNELS when written
  StoredChannel slots[MAX_GROUP_CHANNELS];
} __attribute__((packed));

static constexpr uint16_t CHANNELS_VERSION = 1;

struct StoredContacts {
  uint16_t version;
  uint16_t count;
  StoredContact contacts[MAX_CONTACTS];
} __attribute__((packed));

// temporary buffer for the NVS copy of the contacts (PSRAM when available)
static StoredContacts *alloc_stored_contacts() {
  void *mem = heap_caps_calloc(1, sizeof(StoredContacts), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (mem == nullptr)
    mem = heap_caps_calloc(1, sizeof(StoredContacts), MALLOC_CAP_8BIT);
  return static_cast<StoredContacts *>(mem);
}

void MeshCoreComponent::add_channel(const std::string &name, const std::vector<uint8_t> &secret) {
  this->channel_conf_.push_back({name, secret});
}

void MeshCoreComponent::setup() {
  this->pool_ = new StaticPoolPacketManager(16);
  // the contact table lives in the mesh object: put it in PSRAM when there is one
  void *mem = heap_caps_malloc(sizeof(EsphomeMesh), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (mem == nullptr)
    mem = heap_caps_malloc(sizeof(EsphomeMesh), MALLOC_CAP_8BIT);
  if (mem == nullptr) {
    ESP_LOGE(TAG, "No memory for %u bytes (max_contacts %d)", (unsigned) sizeof(EsphomeMesh), MAX_CONTACTS);
    this->mark_failed();
    return;
  }
  this->mesh_ = new (mem) EsphomeMesh(this, this->radio_, this->clock_, this->rng_, this->rtc_, *this->pool_,
                                      this->tables_);
  this->mesh_->begin_mesh();
  this->telemetry_pref_ = global_preferences->make_preference<uint16_t>(fnv1_hash("meshcore_telemetry"), true);
  uint16_t stored_modes;
  if (this->telemetry_pref_.load(&stored_modes) && (stored_modes >> 8) == 0xA5) {
    this->telemetry_modes_ = stored_modes & 0xFF;
    ESP_LOGI(TAG, "Telemetry permissions from the app: 0x%02X", this->telemetry_modes_);
  }
  this->mesh_->set_telemetry_modes(this->telemetry_modes_);
  this->path_hash_pref_ = global_preferences->make_preference<uint16_t>(fnv1_hash("meshcore_path_hash"), true);
  uint16_t stored_hash;
  uint8_t hash_size = this->yaml_path_hash_size_;
  if (this->path_hash_pref_.load(&stored_hash) && (stored_hash >> 8) == 0xA6 && (stored_hash & 0xFF) >= 1 &&
      (stored_hash & 0xFF) <= 3) {
    hash_size = stored_hash & 0xFF;
    ESP_LOGI(TAG, "Path hash size from the app: %u byte(s)", hash_size);
  }
  this->mesh_->set_path_hash_size(hash_size);
  for (auto &r : this->yaml_regions_)
    this->mesh_->add_region(r.first.c_str(), r.second);
  this->mesh_->set_unscoped_flood(this->unscoped_flood_);
  if (!this->yaml_regions_.empty())
    ESP_LOGI(TAG, "%u region(s), unscoped floods %s", (unsigned) this->yaml_regions_.size(),
             this->unscoped_flood_ ? "forwarded" : "denied");
  // default flood scope: the app's (NVS), else YAML
  this->scope_pref_ = global_preferences->make_preference<StoredScope>(fnv1_hash("meshcore_scope"), true);
  StoredScope ss{};
  if (this->scope_pref_.load(&ss) && ss.magic == SCOPE_MAGIC) {
    ss.name[sizeof(ss.name) - 1] = 0;
    ScopeKey k;
    memcpy(k.key, ss.key, sizeof(k.key));
    this->mesh_->set_default_scope(ss.name, k);
    ESP_LOGI(TAG, "Default flood scope from the app: %s", ss.name[0] ? ss.name : "<null>");
  } else if (!this->yaml_default_scope_.empty()) {
    this->mesh_->set_default_scope(this->yaml_default_scope_, ScopeKey::for_region(this->yaml_default_scope_.c_str()));
  }
  this->load_identity_();

  for (size_t i = 0; i < this->channel_conf_.size() && i < (size_t) MAX_GROUP_CHANNELS; i++) {
    const auto &cc = this->channel_conf_[i];
    ChannelDetails details;
    memset(&details, 0, sizeof(details));
    memcpy(details.channel.secret, cc.secret.data(), std::min(cc.secret.size(), sizeof(details.channel.secret)));
    strncpy(details.name, cc.name.c_str(), sizeof(details.name) - 1);
    this->mesh_->setChannel(i, details);
  }

  this->load_contacts_();
  this->load_position_();
  this->load_radio_();
  this->radio_.setup();
  this->load_channels_();

#ifdef USE_MESHCORE_BLE
  if (this->ble_ != nullptr) {
    this->ble_->setup();
    this->mesh_->set_ble_pin(this->ble_->pin());
  }
#endif
  // the TCP port opens in loop(), once the network is up
}

#ifdef USE_WIFI
// Wi-Fi can be switched from the app (CLI "set wifi.enabled"), e.g. off for a portable node and on for OTA;
// the choice is kept in NVS and wins over the YAML enable_on_boot
bool MeshCoreComponent::wifi_enabled() const {
  return wifi::global_wifi_component != nullptr && !wifi::global_wifi_component->is_disabled();
}

void MeshCoreComponent::set_wifi_enabled(bool on) {
  if (wifi::global_wifi_component == nullptr)
    return;
  uint8_t v = on ? 1 : 2;
  this->wifi_pref_.save(&v);
  global_preferences->sync();
  if (on) {
    wifi::global_wifi_component->enable();
  } else {
    wifi::global_wifi_component->disable();
  }
  ESP_LOGI(TAG, "Wi-Fi %s by the app", on ? "enabled" : "disabled");
}
#endif

struct StoredPosition {
  uint32_t magic;
  uint8_t app_position;  // 1: lat/lon below were set from the app
  uint8_t loc_policy;
  int32_t lat_e6;
  int32_t lon_e6;
} __attribute__((packed));

static constexpr uint32_t POSITION_MAGIC = 0x4D43504F;  // "MCPO"

void MeshCoreComponent::load_position_() {
  this->position_pref_ = global_preferences->make_preference<StoredPosition>(fnv1_hash("meshcore_position"), true);
  StoredPosition sp{};
  if (!this->position_pref_.load(&sp) || sp.magic != POSITION_MAGIC)
    return;
  this->advert_loc_policy_ = sp.loc_policy;
  if (sp.app_position) {
    this->app_position_ = true;
    this->app_lat_e6_ = sp.lat_e6;
    this->app_lon_e6_ = sp.lon_e6;
    this->lat_ = sp.lat_e6 / 1e6;
    this->lon_ = sp.lon_e6 / 1e6;
    this->has_position_ = true;
    ESP_LOGI(TAG, "Position from the app: %.5f, %.5f", this->lat_, this->lon_);
  }
}

void MeshCoreComponent::save_position_() {
  StoredPosition sp{};
  sp.magic = POSITION_MAGIC;
  sp.app_position = this->app_position_ ? 1 : 0;
  sp.loc_policy = this->advert_loc_policy_;
  sp.lat_e6 = this->app_lat_e6_;
  sp.lon_e6 = this->app_lon_e6_;
  this->position_pref_.save(&sp);
  global_preferences->sync();
}

void MeshCoreComponent::set_app_position(int32_t lat_e6, int32_t lon_e6) {
  if (lat_e6 == 0 && lon_e6 == 0) {
    this->app_position_ = false;
    this->lat_ = this->yaml_lat_;
    this->lon_ = this->yaml_lon_;
    this->has_position_ = this->yaml_has_position_;
    ESP_LOGI(TAG, "App cleared its position%s", this->yaml_has_position_ ? ", back to the YAML one" : "");
  } else {
    this->app_position_ = true;
    this->app_lat_e6_ = lat_e6;
    this->app_lon_e6_ = lon_e6;
    this->lat_ = lat_e6 / 1e6;
    this->lon_ = lon_e6 / 1e6;
    this->has_position_ = true;
    ESP_LOGI(TAG, "App set the position: %.5f, %.5f (sent with the next advert)", this->lat_, this->lon_);
  }
  this->save_position_();
}

void MeshCoreComponent::set_advert_loc_policy(uint8_t policy) {
  if (policy == this->advert_loc_policy_)
    return;
  this->advert_loc_policy_ = policy;
  ESP_LOGI(TAG, "Adverts %s the position (app setting)", policy != 0 ? "include" : "leave out");
  this->save_position_();
}

void MeshCoreComponent::set_app_telemetry_modes(uint8_t modes) {
  this->mesh_->set_telemetry_modes(modes);
  if (modes == this->telemetry_modes_)
    return;
  this->telemetry_modes_ = modes;
  uint16_t stored = 0xA500 | modes;
  this->telemetry_pref_.save(&stored);
  global_preferences->sync();
  ESP_LOGI(TAG, "Telemetry permissions set by the app: 0x%02X", modes);
}

void MeshCoreComponent::set_app_default_scope(const std::string &name, const uint8_t *key) {
  ScopeKey k;
  if (!name.empty()) {
    memcpy(k.key, key, sizeof(k.key));
    if (k.is_null())
      k = ScopeKey::for_region(name.c_str());
  }
  this->mesh_->set_default_scope(name, k);
  StoredScope ss{};
  if (name != this->yaml_default_scope_ || (!name.empty() && memcmp(k.key, ScopeKey::for_region(name.c_str()).key, 16) != 0)) {
    ss.magic = SCOPE_MAGIC;  // differs from YAML: kept; else the record is cleared
    strncpy(ss.name, name.c_str(), sizeof(ss.name) - 1);
    memcpy(ss.key, k.key, sizeof(ss.key));
  }
  this->scope_pref_.save(&ss);
  global_preferences->sync();
  ESP_LOGI(TAG, "Default flood scope set by the app: %s", name.empty() ? "<null>" : name.c_str());
}

uint8_t MeshCoreComponent::path_hash_size() const {
  return this->mesh_ != nullptr ? this->mesh_->path_hash_size() : this->yaml_path_hash_size_;
}

void MeshCoreComponent::set_app_path_hash_size(uint8_t size) {
  this->mesh_->set_path_hash_size(size);
  uint16_t stored = size == this->yaml_path_hash_size_ ? 0 : (0xA600 | size);  // the YAML size clears the record
  this->path_hash_pref_.save(&stored);
  global_preferences->sync();
  ESP_LOGI(TAG, "Path hash size set by the app: %u byte(s)%s", size,
           size == this->yaml_path_hash_size_ ? " (the YAML setting)" : "");
}

// Cayenne LPP value encodings (size in bytes, multiplier, signed), as the apps' decoders (pycayennelpp)
struct LppEncoding {
  uint8_t type;
  uint8_t size;
  uint16_t mult;
  bool is_signed;
};
static const LppEncoding LPP_ENCODINGS[] = {
    {0, 1, 1, false},      {2, 2, 100, true},     {100, 4, 1, false},   {101, 2, 1, false},
    {102, 1, 1, false},    {103, 2, 10, true},    {104, 1, 2, false},   {115, 2, 10, false},
    {116, 2, 100, false},  {117, 2, 1000, false}, {118, 4, 1, false},   {120, 1, 1, false},
    {121, 2, 1, true},     {122, 3, 1000, true},  {125, 2, 1, false},   {128, 2, 1, false},
    {130, 4, 1000, false}, {131, 4, 1000, false}, {132, 2, 1, false},   {142, 1, 1, false},
};

static size_t lpp_put(uint8_t *buf, size_t size, uint8_t channel, uint8_t type, double value) {
  const LppEncoding *enc = nullptr;
  for (const auto &e : LPP_ENCODINGS) {
    if (e.type == type)
      enc = &e;
  }
  if (enc == nullptr || std::isnan(value) || size < 2u + enc->size)
    return 0;
  double scaled = std::round(value * enc->mult);
  double max = std::ldexp(1.0, enc->size * 8 - (enc->is_signed ? 1 : 0)) - 1;
  double min = enc->is_signed ? -max - 1 : 0;
  int64_t v = (int64_t) std::max(min, std::min(max, scaled));
  buf[0] = channel;
  buf[1] = type;
  for (int i = 0; i < enc->size; i++)
    buf[2 + i] = (uint8_t) (v >> (8 * (enc->size - 1 - i)));
  return 2 + enc->size;
}

size_t MeshCoreComponent::build_telemetry(uint8_t *buf, size_t size, bool location, bool environment) {
  size_t n = lpp_put(buf, size, 1, 116, this->battery_millivolts() / 1000.0);
  if (location && this->has_position_ && n + 11 <= size) {
    int32_t vals[3] = {(int32_t) std::lround(this->lat_ * 10000), (int32_t) std::lround(this->lon_ * 10000), 0};
    buf[n++] = 1;
    buf[n++] = 136;  // GPS: 3-byte lat / lon (0.0001 deg), 3-byte altitude (0.01 m)
    for (int32_t v : vals) {
      buf[n++] = (v >> 16) & 0xFF;
      buf[n++] = (v >> 8) & 0xFF;
      buf[n++] = v & 0xFF;
    }
  }
#ifdef USE_SENSOR
  if (environment) {
    for (const auto &t : this->telemetry_sensors_) {
      if (t.sensor->has_state())
        n += lpp_put(buf + n, size - n, t.channel, t.lpp_type, t.sensor->get_state());
    }
  }
#endif
  return n;
}

struct StoredRadio {
  uint32_t magic;
  uint32_t freq_khz;
  uint32_t bw_hz;
  uint8_t sf;
  uint8_t cr;
  uint8_t repeat;
} __attribute__((packed));

static constexpr uint32_t RADIO_MAGIC = 0x4D435241;  // "MCRA"

// LoRa bandwidths of the SX126x, in the order of sx126x::SX126X_BW_7810 ..
static const uint32_t LORA_BW_HZ[] = {7810, 10420, 15630, 20830, 31250, 41670, 62500, 125000, 250000, 500000};

bool MeshCoreComponent::repeat_freq_allowed(uint32_t freq_khz) {
  return freq_khz == 433000 || freq_khz == 869495 || freq_khz == 918000;
}

bool MeshCoreComponent::apply_radio_(uint32_t freq_hz, uint32_t bw_hz, uint8_t sf, uint8_t cr) {
  int bw_idx = -1;
  for (size_t k = 0; k < sizeof(LORA_BW_HZ) / sizeof(LORA_BW_HZ[0]); k++) {
    if (bw_hz + bw_hz / 100 >= LORA_BW_HZ[k] && bw_hz <= LORA_BW_HZ[k] + LORA_BW_HZ[k] / 100)
      bw_idx = k;
  }
  if (bw_idx < 0 || sf < 5 || sf > 12 || cr < 5 || cr > 8 || freq_hz < 150000000 || freq_hz > 960000000 ||
      this->sx126x_ == nullptr)
    return false;
  if (freq_hz != this->freq_hz_ || LORA_BW_HZ[bw_idx] != this->radio_.bandwidth_hz() ||
      sf != this->radio_.spreading_factor() || cr != this->radio_.coding_rate()) {
    this->sx126x_->set_frequency(freq_hz);
    this->sx126x_->set_bandwidth(static_cast<sx126x::SX126xBw>(sx126x::SX126X_BW_7810 + bw_idx));
    this->sx126x_->set_spreading_factor(sf);
    this->sx126x_->set_coding_rate(cr - 4);  // LORA_CR_4_5 = 1
    // At boot sx126x is not set up yet (no SPI): its own setup applies these settings
    if (this->sx126x_->is_ready()) {
      this->sx126x_->configure();
      this->radio_.after_configure();
    }
  }
  this->freq_hz_ = freq_hz;
  this->radio_.set_lora_params(sf, LORA_BW_HZ[bw_idx], cr, this->radio_.preamble());
  return true;
}

void MeshCoreComponent::load_radio_() {
  this->radio_pref_ = global_preferences->make_preference<StoredRadio>(fnv1_hash("meshcore_radio"), true);
  StoredRadio sr{};
  if (!this->radio_pref_.load(&sr) || sr.magic != RADIO_MAGIC)
    return;
  if (sr.repeat && !repeat_freq_allowed(sr.freq_khz) && !this->yaml_repeat_)
    sr.repeat = 0;
  if (!this->apply_radio_(sr.freq_khz * 1000, sr.bw_hz, sr.sf, sr.cr))
    return;
  this->repeat_ = sr.repeat != 0;
  ESP_LOGI(TAG, "Radio from the app: %" PRIu32 " kHz, %" PRIu32 " Hz, SF%u, CR4/%u, client repeat %s", sr.freq_khz,
           sr.bw_hz, sr.sf, sr.cr, this->repeat_ ? "on" : "off");
}

bool MeshCoreComponent::set_app_radio(uint32_t freq_khz, uint32_t bw_hz, uint8_t sf, uint8_t cr, bool repeat) {
  if (repeat && this->role_ != ROLE_REPEATER && !repeat_freq_allowed(freq_khz) &&
      !(this->yaml_repeat_ && freq_khz == this->yaml_freq_khz()))
    return false;
  if (!this->apply_radio_(freq_khz * 1000, bw_hz, sf, cr))
    return false;
  if (this->role_ != ROLE_REPEATER)
    this->repeat_ = repeat;
  StoredRadio sr{};
  bool yaml = freq_khz == this->yaml_freq_khz() && this->radio_.bandwidth_hz() == this->yaml_bw_hz_ &&
              sf == this->yaml_sf_ && cr == this->yaml_cr_ && this->repeat_ == this->yaml_repeat_;
  if (!yaml) {
    sr = {RADIO_MAGIC, freq_khz, this->radio_.bandwidth_hz(), sf, cr, (uint8_t) (this->repeat_ ? 1 : 0)};
  }
  this->radio_pref_.save(&sr);
  global_preferences->sync();
  ESP_LOGI(TAG, "Radio set by the app: %" PRIu32 " kHz, %" PRIu32 " Hz, SF%u, CR4/%u, client repeat %s%s", freq_khz,
           this->radio_.bandwidth_hz(), sf, cr, this->repeat_ ? "on" : "off", yaml ? " (the YAML settings)" : "");
  return true;
}

void MeshCoreComponent::load_channels_() {
  this->channels_pref_ =
      global_preferences->make_preference<StoredChannels>(fnv1_hash("meshcore_channels") ^ MAX_GROUP_CHANNELS, true);
  auto *stored = static_cast<StoredChannels *>(heap_caps_calloc(1, sizeof(StoredChannels), MALLOC_CAP_8BIT));
  if (stored == nullptr)
    return;
  int n = 0;
  if (this->channels_pref_.load(stored) && stored->version == CHANNELS_VERSION) {
    for (int i = this->yaml_channel_count(); i < MAX_GROUP_CHANNELS; i++) {
      const StoredChannel &sc = stored->slots[i];
      if (sc.name[0] == 0)
        continue;  // free slot
      ChannelDetails d;
      memset(&d, 0, sizeof(d));
      memcpy(d.name, sc.name, sizeof(d.name) - 1);
      memcpy(d.channel.secret, sc.secret, sizeof(sc.secret));
      this->mesh_->setChannel(i, d);
      n++;
    }
  }
  heap_caps_free(stored);
  if (n > 0)
    ESP_LOGI(TAG, "Restored %d channel(s) set from the app", n);
}

void MeshCoreComponent::save_channels_() {
  auto *stored = static_cast<StoredChannels *>(heap_caps_calloc(1, sizeof(StoredChannels), MALLOC_CAP_8BIT));
  if (stored == nullptr)
    return;
  stored->version = CHANNELS_VERSION;
  stored->count = MAX_GROUP_CHANNELS;
  int n = 0;
  for (int i = this->yaml_channel_count(); i < MAX_GROUP_CHANNELS; i++) {
    ChannelDetails d;
    if (!this->mesh_->getChannel(i, d) || d.name[0] == 0)
      continue;
    memcpy(stored->slots[i].name, d.name, sizeof(stored->slots[i].name));
    memcpy(stored->slots[i].secret, d.channel.secret, sizeof(stored->slots[i].secret));
    n++;
  }
  this->channels_pref_.save(stored);
  global_preferences->sync();
  heap_caps_free(stored);
  ESP_LOGI(TAG, "Saved %d channel(s) set from the app", n);
}

void MeshCoreComponent::reset_contacts_storage() {
  auto *stored = alloc_stored_contacts();
  if (stored == nullptr) {
    ESP_LOGE(TAG, "No memory for the contact store (%u bytes)", (unsigned) sizeof(StoredContacts));
    return;
  }
  memset(stored, 0, sizeof(*stored));
  stored->version = CONTACTS_VERSION;
  this->contacts_pref_.save(stored);
  global_preferences->sync();
  heap_caps_free(stored);
  this->contacts_dirty_ = false;
}

void MeshCoreComponent::load_identity_() {
  auto &id = this->mesh_->identity();
  if (!this->config_key_.empty()) {
    id.readFrom(this->config_key_.data(), this->config_key_.size());
    return;
  }
  this->identity_pref_ = global_preferences->make_preference<StoredIdentity>(fnv1_hash("meshcore_identity"), true);
  StoredIdentity stored{};
  if (this->identity_pref_.load(&stored) && stored.magic == IDENTITY_MAGIC) {
    uint8_t buf[PRV_KEY_SIZE + PUB_KEY_SIZE];
    memcpy(buf, stored.prv, PRV_KEY_SIZE);
    memcpy(buf + PRV_KEY_SIZE, stored.pub, PUB_KEY_SIZE);
    id.readFrom(buf, sizeof(buf));
    return;
  }
  // new identity; 0x00 and 0xFF are reserved first bytes of node hashes
  for (int i = 0; i < 10; i++) {
    id = mesh::LocalIdentity(&this->rng_);
    if (id.pub_key[0] != 0x00 && id.pub_key[0] != 0xFF)
      break;
  }
  stored.magic = IDENTITY_MAGIC;
  uint8_t buf[PRV_KEY_SIZE + PUB_KEY_SIZE];
  id.writeTo(buf, sizeof(buf));
  memcpy(stored.prv, buf, PRV_KEY_SIZE);
  memcpy(stored.pub, id.pub_key, PUB_KEY_SIZE);
  this->identity_pref_.save(&stored);
  global_preferences->sync();
  ESP_LOGI(TAG, "Generated a new identity %s", this->public_key_hex().c_str());
}

void MeshCoreComponent::load_contacts_() {
  this->contacts_pref_ = global_preferences->make_preference<StoredContacts>(fnv1_hash("meshcore_contacts"), true);
  auto *stored = alloc_stored_contacts();
  if (stored == nullptr) {
    ESP_LOGE(TAG, "No memory for the contact store (%u bytes)", (unsigned) sizeof(StoredContacts));
    return;
  }
  if (this->contacts_pref_.load(stored) && stored->version == CONTACTS_VERSION) {
    for (uint16_t i = 0; i < stored->count && i < MAX_CONTACTS; i++) {
      const StoredContact &s = stored->contacts[i];
      ContactInfo c;
      memset(&c, 0, sizeof(c));
      c.id = mesh::Identity(s.pub);
      memcpy(c.name, s.name, sizeof(c.name));
      c.name[sizeof(c.name) - 1] = 0;
      c.type = s.type;
      c.flags = s.flags;
      c.out_path_len = s.out_path_len;
      memcpy(c.out_path, s.out_path, sizeof(c.out_path));
      c.last_advert_timestamp = s.last_advert_timestamp;
      c.lastmod = s.lastmod;
      c.gps_lat = s.gps_lat;
      c.gps_lon = s.gps_lon;
      if (!this->mesh_->addContact(c))
        break;
    }
    ESP_LOGI(TAG, "Loaded %d contact(s)", this->mesh_->getNumContacts());
  }
  heap_caps_free(stored);
}

void MeshCoreComponent::save_contacts_() {
  auto *stored = alloc_stored_contacts();
  if (stored == nullptr) {
    ESP_LOGE(TAG, "No memory for the contact store (%u bytes)", (unsigned) sizeof(StoredContacts));
    return;
  }
  memset(stored, 0, sizeof(*stored));
  stored->version = CONTACTS_VERSION;
  ContactsIterator iter = this->mesh_->startContactsIterator();
  ContactInfo c;
  while (stored->count < MAX_CONTACTS && iter.hasNext(this->mesh_, c)) {
    StoredContact &s = stored->contacts[stored->count++];
    memcpy(s.pub, c.id.pub_key, PUB_KEY_SIZE);
    memcpy(s.name, c.name, sizeof(s.name));
    s.type = c.type;
    s.flags = c.flags;
    s.out_path_len = c.out_path_len;
    memcpy(s.out_path, c.out_path, sizeof(s.out_path));
    s.last_advert_timestamp = c.last_advert_timestamp;
    s.lastmod = c.lastmod;
    s.gps_lat = c.gps_lat;
    s.gps_lon = c.gps_lon;
  }
  this->contacts_pref_.save(stored);
  global_preferences->sync();
  ESP_LOGD(TAG, "Saved %u contact(s)", stored->count);
  heap_caps_free(stored);
}

void MeshCoreComponent::publish_stats_() {
  auto pub = [this](uint8_t stat, float value) {
    if (this->stat_sensors_[stat] != nullptr)
      this->stat_sensors_[stat]->publish_state(value);
  };
  int nf = this->radio_.getNoiseFloor();
  if (nf != 0)  // 0: not measured yet
    pub(STAT_NOISE_FLOOR, nf);
  if (this->radio_.rx_count() != 0) {  // last packet's values, once there is one
    pub(STAT_LAST_RSSI, this->radio_.getLastRSSI());
    pub(STAT_LAST_SNR, this->radio_.getLastSNR());
  }
  pub(STAT_PACKETS_RECEIVED, this->radio_.rx_count());
  pub(STAT_PACKETS_SENT, this->radio_.tx_count());
  pub(STAT_RECV_ERRORS, this->radio_.recv_errors());
  pub(STAT_FLOOD_DUPS, this->tables_.flood_dups());
  pub(STAT_DIRECT_DUPS, this->tables_.direct_dups());
  pub(STAT_TX_AIRTIME, this->mesh_->getTotalAirTime() / 1000.0f);
  pub(STAT_RX_AIRTIME, this->mesh_->getReceiveAirTime() / 1000.0f);
  pub(STAT_TX_QUEUE, this->mesh_->queue_len());
}

void MeshCoreComponent::loop() {
  if (this->mesh_ == nullptr)
    return;
  this->mesh_->loop();
  if (millis() - this->last_sensor_publish_ >= this->sensor_interval_ms_) {
    this->last_sensor_publish_ = millis();
    this->publish_stats_();
  }
#ifdef USE_WIFI
  if (!this->wifi_restored_ && wifi::global_wifi_component != nullptr) {
    this->wifi_restored_ = true;
    this->wifi_pref_ = global_preferences->make_preference<uint8_t>(fnv1_hash("meshcore_wifi"), true);
    uint8_t v = 0;
    if (this->wifi_pref_.load(&v) && v != 0) {
      bool on = v == 1;
      if (on != this->wifi_enabled()) {
        ESP_LOGI(TAG, "Wi-Fi %s (set from the app)", on ? "on" : "off");
        if (on)
          wifi::global_wifi_component->enable();
        else
          wifi::global_wifi_component->disable();
      }
    }
  }
#endif
  // one app at a time: replies go to the transport the last command came from
  for (FrameTransport *t : this->transports_) {
    bool was = t->connected();
    size_t len = t->loop(this->frame_buf_);
    if (len > 0) {
      if (this->active_ != t) {
        this->active_ = t;
        this->mesh_->set_transport(t);
        this->mesh_->app_disconnected();  // a contact list in progress belonged to the other app
      }
      this->mesh_->handle_frame(this->frame_buf_, len);
    }
    if (was && !t->connected() && t == this->active_)
      this->mesh_->app_disconnected();
  }
  if (!this->transports_.empty())
    this->mesh_->companion_loop();

  uint32_t now = millis();
  if (this->channels_dirty_ && (int32_t) (now - this->channels_save_at_) >= 0) {
    this->channels_dirty_ = false;
    this->save_channels_();
  }
  if (this->contacts_dirty_ && (int32_t) (now - this->contacts_save_at_) >= 0) {
    this->contacts_dirty_ = false;
    this->save_contacts_();
  }

  if (!this->clock_warned_ && now > BOOT_ADVERT_DELAY_MS && !IdfRTC::system_time_valid()) {
    this->clock_warned_ = true;
    ESP_LOGW(TAG, "System clock not set (no 'time:' sync); using build time + uptime. After a reboot peers may "
                  "ignore this node's adverts until the clock passes the last one they saw");
  }
  if (!this->boot_advert_sent_ && now > BOOT_ADVERT_DELAY_MS) {
    this->boot_advert_sent_ = true;
    this->send_advert(true);
  } else if (this->boot_advert_sent_ && this->advert_interval_ms_ != 0 &&
             now - this->last_advert_ > this->advert_interval_ms_) {
    this->send_advert(true);
  }
}

void MeshCoreComponent::send_advert(bool flood) {
  if (this->mesh_ == nullptr)
    return;
  uint8_t type = this->role_ == ROLE_REPEATER ? ADV_TYPE_REPEATER : ADV_TYPE_CHAT;
  mesh::Packet *pkt = this->mesh_->create_advert(type, this->node_name_.c_str(),
                                                 this->has_position_ && this->advert_loc_policy_ != 0, this->lat_,
                                                 this->lon_);
  if (pkt == nullptr) {
    ESP_LOGW(TAG, "Advert: no free packet");
    return;
  }
  if (flood) {
    this->mesh_->send_flood(pkt);
  } else {
    this->mesh_->send_zero_hop(pkt);
  }
  this->last_advert_ = millis();
  ESP_LOGI(TAG, "Advert sent (%s)", flood ? "flood" : "zero hop");
}

bool MeshCoreComponent::send_channel_message(const std::string &channel, const std::string &text) {
  if (this->mesh_ == nullptr)
    return false;
  for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
    ChannelDetails details;
    if (!this->mesh_->getChannel(i, details) || details.name[0] == 0)
      continue;
    if (!channel.empty() && channel != details.name)
      continue;
    std::string msg = text.substr(0, MAX_TEXT_LEN);
    bool ok = this->mesh_->sendGroupMessage(this->rtc_.getCurrentTime(), details.channel, this->node_name_.c_str(),
                                            msg.c_str(), msg.size());
    ESP_LOGI(TAG, "[%s] send: %s%s", details.name, msg.c_str(), ok ? "" : " (failed)");
    return ok;
  }
  ESP_LOGW(TAG, "No channel '%s'", channel.c_str());
  return false;
}

// by name prefix, or by hex public key prefix
ContactInfo *MeshCoreComponent::find_contact_(const std::string &to) {
  ContactInfo *c = this->mesh_->searchContactsByPrefix(to.c_str());
  if (c != nullptr)
    return c;
  if (to.size() >= 2 && to.size() % 2 == 0 && to.size() <= 2 * PUB_KEY_SIZE) {
    uint8_t prefix[PUB_KEY_SIZE];
    if (mesh::Utils::fromHex(prefix, to.size() / 2, to.c_str()))
      return this->mesh_->lookupContactByPubKey(prefix, to.size() / 2);
  }
  return nullptr;
}

bool MeshCoreComponent::send_direct_message(const std::string &to, const std::string &text) {
  if (this->mesh_ == nullptr)
    return false;
  ContactInfo *c = this->find_contact_(to);
  if (c == nullptr) {
    ESP_LOGW(TAG, "No contact '%s'", to.c_str());
    return false;
  }
  std::string msg = text.substr(0, MAX_TEXT_LEN);
  uint32_t est_timeout, ack = 0;
  int r = this->mesh_->sendMessage(*c, this->rtc_.getCurrentTime(), 0, msg.c_str(), ack, est_timeout);
  this->mesh_->track_ack(ack, c);
  ESP_LOGI(TAG, "To '%s': %s (%s)", c->name, msg.c_str(),
           r == MSG_SEND_SENT_DIRECT ? "direct" : r == MSG_SEND_SENT_FLOOD ? "flood" : "failed");
  return r != MSG_SEND_FAILED;
}

std::string MeshCoreComponent::public_key_hex() const {
  if (this->mesh_ == nullptr)
    return "";
  char buf[2 * PUB_KEY_SIZE + 1];
  mesh::Utils::toHex(buf, this->mesh_->identity().pub_key, PUB_KEY_SIZE);
  return buf;
}

void MeshCoreComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "MeshCore:");
  ESP_LOGCONFIG(TAG, "  Name: %s", this->node_name_.c_str());
  ESP_LOGCONFIG(TAG, "  Role: %s%s", this->role_ == ROLE_REPEATER ? "repeater" : "client",
                this->repeat_ ? " (client repeat)" : "");
  ESP_LOGCONFIG(TAG, "  Public key: %s", this->public_key_hex().c_str());
  if (this->has_position_)
    ESP_LOGCONFIG(TAG, "  Position: %.6f, %.6f", this->lat_, this->lon_);
  ESP_LOGCONFIG(TAG, "  Advert interval: %" PRIu32 " s", this->advert_interval_ms_ / 1000);
  for (const auto &cc : this->channel_conf_)
    ESP_LOGCONFIG(TAG, "  Channel: %s (%u-bit key)", cc.name.c_str(), (unsigned) cc.secret.size() * 8);
  ESP_LOGCONFIG(TAG, "  Channel slots: %d (%d from YAML, the rest settable from the app)", MAX_GROUP_CHANNELS,
                this->yaml_channel_count());
  if (this->mesh_ != nullptr)
    ESP_LOGCONFIG(TAG, "  Contacts: %d of %d", this->mesh_->getNumContacts(), MAX_CONTACTS);
  if (this->tcp_ != nullptr)
    ESP_LOGCONFIG(TAG, "  App (companion) TCP port: %u", this->tcp_->port());
#ifdef USE_MESHCORE_BLE
  if (this->ble_ != nullptr)
    ESP_LOGCONFIG(TAG, "  App (companion) BLE: '%s', PIN %06" PRIu32, this->ble_->device_name().c_str(),
                  this->ble_->pin());
#endif
}

}  // namespace meshcore
}  // namespace esphome
