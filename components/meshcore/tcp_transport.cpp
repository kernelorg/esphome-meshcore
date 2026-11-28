// Companion protocol transport over TCP (as MeshCore's SerialWifiInterface, port 5000 by default)
#include "meshcore.h"

#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include "esphome/components/network/util.h"

#include <lwip/sockets.h>
#include <lwip/inet.h>
#include <fcntl.h>
#include <cerrno>

namespace esphome {
namespace meshcore {

static const char *const TAG = "meshcore.tcp";

static constexpr uint8_t FRAME_FROM_APP = '<';
static constexpr uint8_t FRAME_TO_APP = '>';
static constexpr size_t TX_MAX = 8 * 1024;               // drop the client if it stops reading
static constexpr uint32_t IDLE_TIMEOUT_MS = 15 * 60000;  // apps poll far more often

void TcpTransport::setup() {
  int fd = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (fd < 0) {
    ESP_LOGE(TAG, "socket() failed: %d", errno);
    return;
  }
  int one = 1;
  lwip_setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  struct sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(this->port_);
  if (lwip_bind(fd, (struct sockaddr *) &addr, sizeof(addr)) < 0 || lwip_listen(fd, 1) < 0) {
    ESP_LOGE(TAG, "Cannot listen on port %u: %d", this->port_, errno);
    lwip_close(fd);
    return;
  }
  lwip_fcntl(fd, F_SETFL, lwip_fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
  this->listen_fd_ = fd;
  ESP_LOGI(TAG, "Companion (app) TCP port %u", this->port_);
}

void TcpTransport::close_client_(const char *why) {
  if (this->client_fd_ < 0)
    return;
  ESP_LOGI(TAG, "App disconnected (%s)", why);
  lwip_close(this->client_fd_);
  this->client_fd_ = -1;
  this->rx_.clear();
  this->tx_.clear();
}

void TcpTransport::write_frame(const uint8_t *data, size_t len) {
  if (this->client_fd_ < 0 || len == 0 || len > MAX_FRAME_SIZE)
    return;
  if (this->tx_.size() + len + 3 > TX_MAX) {
    this->close_client_("not reading");
    return;
  }
  this->tx_.push_back(FRAME_TO_APP);
  this->tx_.push_back(len & 0xFF);
  this->tx_.push_back(len >> 8);
  this->tx_.insert(this->tx_.end(), data, data + len);
  this->flush_();
}

void TcpTransport::flush_() {
  while (this->client_fd_ >= 0 && !this->tx_.empty()) {
    ssize_t n = lwip_write(this->client_fd_, this->tx_.data(), this->tx_.size());
    if (n > 0) {
      this->tx_.erase(this->tx_.begin(), this->tx_.begin() + n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
      return;
    this->close_client_("write failed");
  }
}

size_t TcpTransport::loop(uint8_t *dest) {
  if (this->listen_fd_ < 0) {
    // lwIP is up only once the network component has started; open the port when connected
    if (!network::is_connected() || millis() - this->last_listen_try_ < 5000)
      return 0;
    this->last_listen_try_ = millis();
    this->setup();
    if (this->listen_fd_ < 0)
      return 0;
  }

  // a new connection replaces the current one, as upstream
  struct sockaddr_in peer {};
  socklen_t plen = sizeof(peer);
  int fd = lwip_accept(this->listen_fd_, (struct sockaddr *) &peer, &plen);
  if (fd >= 0) {
    this->close_client_("replaced by a new connection");
    lwip_fcntl(fd, F_SETFL, lwip_fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    int one = 1;
    lwip_setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    this->client_fd_ = fd;
    this->last_rx_ = millis();
    ESP_LOGI(TAG, "App connected from %s", inet_ntoa(peer.sin_addr));
  }
  if (this->client_fd_ < 0)
    return 0;

  uint8_t buf[256];
  for (;;) {
    ssize_t n = lwip_read(this->client_fd_, buf, sizeof(buf));
    if (n > 0) {
      this->rx_.insert(this->rx_.end(), buf, buf + n);
      this->last_rx_ = millis();
      if (this->rx_.size() > 4 * MAX_FRAME_SIZE)
        break;
      continue;
    }
    if (n == 0) {
      this->close_client_("closed by the app");
      return 0;
    }
    if (errno != EAGAIN && errno != EWOULDBLOCK) {
      this->close_client_("read error");
      return 0;
    }
    break;
  }
  if (millis() - this->last_rx_ > IDLE_TIMEOUT_MS) {
    this->close_client_("idle");
    return 0;
  }
  this->flush_();

  // one frame per call: type, 16-bit little-endian length, data
  while (this->rx_.size() >= 3) {
    uint8_t type = this->rx_[0];
    size_t len = this->rx_[1] | (this->rx_[2] << 8);
    if (this->rx_.size() < 3 + len)
      return 0;
    bool ok = type == FRAME_FROM_APP && len > 0 && len <= MAX_FRAME_SIZE;
    if (ok)
      memcpy(dest, &this->rx_[3], len);
    else
      ESP_LOGD(TAG, "Skipping frame type 0x%02x, %u bytes", type, (unsigned) len);
    this->rx_.erase(this->rx_.begin(), this->rx_.begin() + 3 + len);
    if (ok)
      return len;
  }
  return 0;
}

}  // namespace meshcore
}  // namespace esphome
