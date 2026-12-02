/*
 * Nartis RF Meter - ESPHome Component Implementation
 *
 * Non-blocking state machine orchestrating the RadioHal backend, RF framing,
 * and the DLMS client. Nothing below this line knows which radio chip is fitted:
 * every exchange with it goes through radio_ (radio_hal.h).
 */

#include "nartis_rf_meter.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/time.h"

#include <algorithm>
#include <cstring>
#include <ctime>

namespace esphome::nartis_rf_meter {

static const char *const TAG = "nartis_rf_meter";
static constexpr size_t ADDR_SIZE = 8;  // RF address length in bytes

// Defined below (after the lifecycle methods); forward-declared so update() can
// log the current state name.
static const LogString *state_to_str(NartisRfMeterComponent::State s);

void NartisRfMeterComponent::setup() {
  ESP_LOGI(TAG, "Nartis RF Meter: deferring init 2s for network log viewers...");
  this->set_timeout(2000, [this]() { this->setup_continue_(); });
}

void NartisRfMeterComponent::setup_continue_() {
  ESP_LOGI(TAG, "Setting up Nartis RF Meter...");

  if (radio_ == nullptr) {
    ESP_LOGE(TAG, "No radio configured");
    this->mark_failed();
    return;
  }

  if (!radio_->init()) {
    ESP_LOGE(TAG, "%s initialization failed!", radio_->radio_name());
    this->mark_failed();
    return;
  }

  // One-time wiring self-test. On the CMT2300A this is the GPIO3/INT2 line check,
  // and it is decisive: RX is impossible if the chip's interrupt line isn't
  // reaching the configured pin. Advisory - the result is logged by the backend
  // and we carry on either way, because a backend with nothing to test passes
  // trivially and a soft failure is still worth attempting to talk through.
  radio_->self_test();

  derive_rf_address_();

  rf_.set_address(address_);
  rf_.set_aes_key(aes_key_);

  dlms_.set_credentials(PASSWORD_, CLIENT_ADDRESS_, SERVER_ADDRESS_);

  // Restore a previously-paired session from NVS (key, counters, meter address).
  // Keyed by meter serial so swapping the configured meter starts fresh. Done
  // AFTER set_aes_key(aes_key_) above so a restored session key overrides the
  // bootstrap key.
  pref_ = esphome::global_preferences->make_preference<NvsPairingState>(
      esphome::fnv1_hash(std::string("nartis_rf_meter_session_") + meter_serial_));
  load_pairing_state_();

  // Ready and idle. Cycles are driven entirely by update() on the polling
  // interval: the first update() tick kicks the first cycle (pairing if not yet
  // paired, otherwise straight to reading); each later tick reuses the session.
  set_state_(State::IDLE);

  ESP_LOGI(TAG, "Nartis RF Meter ready. %d sensor(s) registered.", (int) sensors_.size());
  char hex_buf[format_hex_pretty_size(AES_KEY_SIZE)];
  ESP_LOGI(TAG, "AES key: %s", format_hex_pretty_to(hex_buf, aes_key_, AES_KEY_SIZE, '.'));
  uint8_t addr_bytes[8];
  address_.to_bytes(addr_bytes);
  ESP_LOGI(TAG, "RF address (8 bytes): %s", format_hex_pretty_to(hex_buf, addr_bytes, ADDR_SIZE, '.'));
}

void NartisRfMeterComponent::start_cycle_() {
  session_start_ms_ = esphome::millis();  // start of the meter session - measured to PUBLISH
  current_sensor_idx_ = 0;
  retry_count_ = 0;
  get_retry_count_ = 0;
  get_retry_wait_ = false;
  wake_retry_wait_ = false;
  get_pending_ = false;
  rekey_count_ = 0;
  pair_retry_ = 0;
  rx_parse_retries_ = 0;
  foreign_ciu_frames_ = 0;
  // Prime EVERY cycle. Pairing (key, RF counters) survives between cycles, but
  // the meter treats the first GET of each wake session as a service request
  // whose answer can arrive on the NEXT GET. Priming makes that late answer a
  // throwaway normal-get instead of the first user batch. next_get_invoke_id_
  // is deliberately not reset, so ids keep advancing across cycles.
  session_primed_ = false;
  batch_start_idx_ = 0;
  batch_count_ = 0;
  for (auto &entry : sensors_) entry.last_value = DlmsValue{};
  // With a pinned channel, skip the RSSI scan and go straight to channel setup.
  set_state_(fix_channel_ >= 0 ? State::CHANNEL_SELECT : State::RSSI_SCAN);
}

void NartisRfMeterComponent::abort_to_idle_(const char *reason) {
  ESP_LOGW(TAG, "%s - returning to IDLE, will retry on next update().", reason);
  finish_rx_();
  radio_->go_sleep();
  note_cycle_failure_();
  // Persist whatever counter advances this (failed) cycle made so the meter
  // never sees a replayed counter after a reboot. note_cycle_failure_() may have
  // torn the pairing down (reset_pairing_state_ already saved the cleared blob);
  // this save then just refreshes counters for a still-paired session.
  save_pairing_state_();
  set_state_(State::IDLE);
}

void NartisRfMeterComponent::note_cycle_failure_() {
  // Pairing-phase failures self-heal: paired_ is still false, so the next
  // update() re-pairs anyway - don't count those toward the re-pair budget.
  if (!paired_) return;
  consecutive_read_failures_++;
  ESP_LOGW(TAG, "Read cycle failed (%u/%u consecutive)",
           consecutive_read_failures_, MAX_READ_FAILURES_BEFORE_REPAIR_);
  if (consecutive_read_failures_ >= MAX_READ_FAILURES_BEFORE_REPAIR_) {
    ESP_LOGW(TAG, "Too many failed reads - dropping pairing; will re-pair next cycle.");
    reset_pairing_state_();
  }
}

void NartisRfMeterComponent::reset_pairing_state_() {
  paired_ = false;
  session_primed_ = false;
  consecutive_read_failures_ = 0;
  // Restart the TX sequence counters at their fresh-pairing values. aes_key_
  // still holds the bootstrap key (only rf_'s internal key was overwritten by
  // the meter-assigned session key at 0x53) - restore it so the re-pair ACK
  // encrypts under the factory key again.
  data_seq_ = 2;
  beacon_seq_ = 1;
  rf_.set_aes_key(aes_key_);
  rf_.set_frame_counter(0);
  rf_.reset_rx_counter();
  rf_.set_last_nested_rx_counter(0);
  // Persist the cleared state so a reboot before the next pairing doesn't
  // restore the stale session.
  save_pairing_state_();
}

void NartisRfMeterComponent::load_pairing_state_() {
  NvsPairingState s{};
  if (!pref_.load(&s)) {
    ESP_LOGI(TAG, "Pairing restore: NONE - no saved session in NVS, will pair on first cycle");
    return;
  }
  if (s.version != NVS_STATE_VERSION_) {
    ESP_LOGW(TAG, "Pairing restore: FAIL - NVS version %u != expected %u, will re-pair",
             (unsigned) s.version, (unsigned) NVS_STATE_VERSION_);
    return;
  }
  if (!s.paired) {
    ESP_LOGI(TAG, "Pairing restore: NONE - saved session marked unpaired, will pair");
    return;
  }
  // Guard against a key saved for a different meter (config changed): the key's
  // first 12 bytes are the meter serial in ASCII.
  if (meter_serial_.size() >= 12 && memcmp(s.aes_key, meter_serial_.c_str(), 12) != 0) {
    ESP_LOGW(TAG, "Pairing restore: FAIL - saved key is for a different meter serial, will re-pair");
    return;
  }
  // Guard against our own identity changing (ciu_serial / ciu_address / MAC):
  // the meter only answers the CIU address it paired with. address_ was already
  // derived in setup() before this runs, so compare the saved pair-time address.
  uint8_t our_addr[8];
  address_.to_bytes(our_addr);
  if (memcmp(s.ciu_addr, our_addr, 8) != 0) {
    char saved_hex[format_hex_pretty_size(ADDR_SIZE)];
    char our_hex[format_hex_pretty_size(ADDR_SIZE)];
    ESP_LOGW(TAG, "Pairing restore: FAIL - saved session is for a different CIU address "
                  "(%s), our address is now %s - will re-pair",
             format_hex_pretty_to(saved_hex, s.ciu_addr, ADDR_SIZE, '.'),
             format_hex_pretty_to(our_hex, our_addr, ADDR_SIZE, '.'));
    return;
  }

  rf_.set_aes_key(s.aes_key);
  rf_.set_meter_address(RfAddress::from_bytes(s.meter_addr));
  // Skip the TX counter ahead so any value used in an unsaved in-flight cycle
  // before a crash is never reused (meter rejects rewound/replayed counters).
  rf_.set_frame_counter(s.frame_counter + FRAME_COUNTER_MARGIN_);
  rf_.set_last_rx_counter(s.last_rx_counter);
  rf_.set_last_nested_rx_counter(s.last_nested_rx_counter);
  data_seq_ = s.data_seq;
  beacon_seq_ = s.beacon_seq;
  paired_ = true;
  // Re-prime once after reboot: the freshly-rebooted CIU re-sends the priming
  // get-request-normal in case the meter no longer treats us as primed. Cheap
  // (one frame) and reuses the restored key/counters.
  session_primed_ = false;

  char meter_hex[format_hex_pretty_size(ADDR_SIZE)];
  ESP_LOGI(TAG, "Pairing restore: OK - meter=%s, frame_counter=%u (+%u margin), rx=%u, nested_rx=%u",
           format_hex_pretty_to(meter_hex, s.meter_addr, ADDR_SIZE, '.'),
           (unsigned) s.frame_counter, (unsigned) FRAME_COUNTER_MARGIN_,
           (unsigned) s.last_rx_counter, (unsigned) s.last_nested_rx_counter);
}

void NartisRfMeterComponent::save_pairing_state_() {
  NvsPairingState s{};
  s.version = NVS_STATE_VERSION_;
  rf_.get_aes_key(s.aes_key);
  RfAddress meter = rf_.get_meter_address();
  meter.to_bytes(s.meter_addr);
  address_.to_bytes(s.ciu_addr);
  s.frame_counter = rf_.get_frame_counter();
  s.last_rx_counter = rf_.get_last_rx_counter();
  s.last_nested_rx_counter = rf_.get_last_nested_rx_counter();
  s.data_seq = data_seq_;
  s.beacon_seq = beacon_seq_;
  s.paired = paired_ ? 1 : 0;
  s._pad = 0;
  if (pref_.save(&s)) {
    ESP_LOGD(TAG, "Session saved to NVS (paired=%u, frame_counter=%u)",
             (unsigned) s.paired, (unsigned) s.frame_counter);
  } else {
    ESP_LOGW(TAG, "Failed to save session to NVS");
  }
}

void NartisRfMeterComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Nartis RF Meter:");
  if (radio_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Radio: %s", radio_->radio_name());
    radio_->dump_config();  // wiring and whatever else the backend wants shown
  } else {
    ESP_LOGCONFIG(TAG, "  Radio: NONE CONFIGURED");
  }
  ESP_LOGCONFIG(TAG, "  Address: manufacturer_id=0x%04X, address_id=0x%08X, version=%d, type=%d",
                address_.manufacturer_id, (unsigned) address_.address_id,
                address_.version, address_.device_type);
  ESP_LOGCONFIG(TAG, "  DLMS: client=%d, server=%d", CLIENT_ADDRESS_, SERVER_ADDRESS_);
  ESP_LOGCONFIG(TAG, "  Read guard: priming every cycle, invoke-id check %s, %u attempts per GET",
                invoke_id_check_ ? "ON" : "OFF (logged only)", GET_REPLY_MAX_RETRIES_);
  if (fix_channel_ >= 0) {
    ESP_LOGCONFIG(TAG, "  Channel: fixed %d (RSSI auto-scan disabled)", fix_channel_);
  } else {
    ESP_LOGCONFIG(TAG, "  Channel: RSSI auto-scan");
  }
  ESP_LOGCONFIG(TAG, "  TX channel: fixed CH0 (%.3f MHz), RX follows the advertised reply channel 1..3",
                channel_tx_hz() / 1e6f);
  ESP_LOGCONFIG(TAG, "  Sensors: %d registered", (int) sensors_.size());

  for (size_t i = 0; i < sensors_.size(); i++) {
    const auto &entry = sensors_[i];
    const char *name = entry.sensor ? entry.sensor->get_name().c_str()
                                    : (entry.text_sensor ? entry.text_sensor->get_name().c_str() : "?");
    ESP_LOGCONFIG(TAG, "    [%d] %s - OBIS %d.%d.%d.%d.%d.%d class=%d attr=%d",
                  (int) i, name,
                  entry.obis.bytes[0], entry.obis.bytes[1], entry.obis.bytes[2],
                  entry.obis.bytes[3], entry.obis.bytes[4], entry.obis.bytes[5],
                  entry.class_id, entry.attr_id);
  }
}

void NartisRfMeterComponent::update() {
  // The polling interval is the read cadence. Only start a cycle when idle:
  //   - NOT_INITIALIZED: HAL still in the 2 s setup defer; next tick will catch it.
  //   - any active state: a cycle is still running; skip this tick.
  // start_cycle_() always begins at RSSI scan -> channel select; the pair-vs-read
  // decision then happens in handle_channel_select_() based on paired_.
  if (state_ == State::NOT_INITIALIZED) {
    return;
  }
  if (state_ != State::IDLE) {
    ESP_LOGD(TAG, "update(): cycle still running (%s) - skipping this tick",
             LOG_STR_ARG(state_to_str(state_)));
    return;
  }
  start_cycle_();
}

void NartisRfMeterComponent::request_repair() {
  ESP_LOGI(TAG, "Re-pair requested - will drop the session and re-pair after the "
                "current cycle finishes.");
  repair_requested_ = true;
}

void NartisRfMeterComponent::request_read_now() {
  ESP_LOGI(TAG, "Read requested - will start a fresh cycle when idle.");
  read_now_requested_ = true;
}

void NartisRfMeterComponent::loop() {
  if (state_ == State::NOT_INITIALIZED || state_ == State::IDLE) {
    // Honor pending manual requests only while idle, so they never interrupt an
    // in-flight read/pairing cycle.
    if (state_ == State::IDLE && repair_requested_) {
      repair_requested_ = false;
      ESP_LOGW(TAG, "Re-pairing now - dropping the saved session and starting a fresh handshake.");
      reset_pairing_state_();
      start_cycle_();
    } else if (state_ == State::IDLE && read_now_requested_) {
      read_now_requested_ = false;
      ESP_LOGI(TAG, "Read now - starting a fresh cycle (pairing session kept).");
      start_cycle_();
    }
    return;
  }
  handle_state_();
}

static constexpr uint8_t NARTIS_PAIRING_SALT[4] = {0xBD, 0x02, 0x9B, 0xBE};

void NartisRfMeterComponent::set_meter_serial(const std::string &s) {
  meter_serial_ = s;

  // Build the INITIAL/bootstrap AES-128-GCM key, used only until pairing:
  //   key[0..11]  = ASCII bytes of the 12-digit meter serial
  //   key[12..15] = placeholder suffix (NARTIS_PAIRING_SALT)
  // The real operational key is meter-assigned: during pairing the meter
  // delivers ASCII(serial) + a fresh per-pairing 4-byte suffix inside the 0x53
  // SESSION_SETUP (GCM-encrypted under the factory key), and that replaces this
  // via set_aes_key() - see the 0x53 handler. The suffix is NOT a fixed
  // constant; BD 02 9B BE was just one observed pair's value.
  memset(aes_key_, 0, AES_KEY_SIZE);
  size_t copy_len = s.size();
  if (copy_len > 12) copy_len = 12;
  memcpy(aes_key_, s.c_str(), copy_len);
  memcpy(aes_key_ + 12, NARTIS_PAIRING_SALT, 4);
}

void NartisRfMeterComponent::register_sensor(esphome::sensor::Sensor *s,
                                             const ObisCode &obis,
                                             uint16_t class_id, uint8_t attr_id) {
  SensorEntry entry;
  entry.sensor = s;
  entry.obis = obis;
  entry.class_id = class_id;
  entry.attr_id = attr_id;
  sensors_.push_back(entry);
}

void NartisRfMeterComponent::register_text_sensor(esphome::text_sensor::TextSensor *s,
                                                  const ObisCode &obis,
                                                  uint16_t class_id, uint8_t attr_id) {
  SensorEntry entry;
  entry.text_sensor = s;
  entry.obis = obis;
  entry.class_id = class_id;
  entry.attr_id = attr_id;
  sensors_.push_back(entry);
}

static const LogString *state_to_str(NartisRfMeterComponent::State s) {
  switch (s) {
    case NartisRfMeterComponent::State::NOT_INITIALIZED: return LOG_STR("NOT_INITIALIZED");
    case NartisRfMeterComponent::State::IDLE: return LOG_STR("IDLE");
    case NartisRfMeterComponent::State::RSSI_SCAN: return LOG_STR("RSSI_SCAN");
    case NartisRfMeterComponent::State::CHANNEL_SELECT: return LOG_STR("CHANNEL_SELECT");
    case NartisRfMeterComponent::State::PAIR_PROBE_TX: return LOG_STR("PAIR_PROBE_TX");
    case NartisRfMeterComponent::State::PAIR_PROBE_WAIT_TX_DONE: return LOG_STR("PAIR_PROBE_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::PAIR_PROBE_WAIT_RESPONSE: return LOG_STR("PAIR_PROBE_WAIT_RESPONSE");
    case NartisRfMeterComponent::State::PAIR_ACK_TX: return LOG_STR("PAIR_ACK_TX");
    case NartisRfMeterComponent::State::PAIR_ACK_WAIT_TX_DONE: return LOG_STR("PAIR_ACK_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::PAIR_ACK_WAIT_RESPONSE: return LOG_STR("PAIR_ACK_WAIT_RESPONSE");
    case NartisRfMeterComponent::State::PAIR_MODE6_TX: return LOG_STR("PAIR_MODE6_TX");
    case NartisRfMeterComponent::State::PAIR_MODE6_WAIT_TX_DONE: return LOG_STR("PAIR_MODE6_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::PAIR_WAIT_READY: return LOG_STR("PAIR_WAIT_READY");
    case NartisRfMeterComponent::State::WAKE_BEACON_TX: return LOG_STR("WAKE_BEACON_TX");
    case NartisRfMeterComponent::State::WAKE_BEACON_WAIT_TX_DONE: return LOG_STR("WAKE_BEACON_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::WAKE_WAIT_ACK: return LOG_STR("WAKE_WAIT_ACK");
    case NartisRfMeterComponent::State::READ_REQUEST_TX: return LOG_STR("READ_REQUEST_TX");
    case NartisRfMeterComponent::State::READ_REQUEST_WAIT_TX_DONE: return LOG_STR("READ_REQUEST_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::READ_WAIT_REQUEST_ACK: return LOG_STR("READ_WAIT_REQUEST_ACK");
    case NartisRfMeterComponent::State::READ_POLL_BEACON_TX: return LOG_STR("READ_POLL_BEACON_TX");
    case NartisRfMeterComponent::State::READ_POLL_BEACON_WAIT_TX_DONE: return LOG_STR("READ_POLL_BEACON_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::READ_WAIT_DATA: return LOG_STR("READ_WAIT_DATA");
    case NartisRfMeterComponent::State::READ_CLOSE_BEACON_TX: return LOG_STR("READ_CLOSE_BEACON_TX");
    case NartisRfMeterComponent::State::READ_CLOSE_BEACON_WAIT_TX_DONE: return LOG_STR("READ_CLOSE_BEACON_WAIT_TX_DONE");
    case NartisRfMeterComponent::State::READ_WAIT_CLOSE_ACK: return LOG_STR("READ_WAIT_CLOSE_ACK");
    case NartisRfMeterComponent::State::PUBLISH: return LOG_STR("PUBLISH");
    case NartisRfMeterComponent::State::ERROR_RECOVERY: return LOG_STR("ERROR_RECOVERY");
    default: return LOG_STR("UNKNOWN");
  }
}

void NartisRfMeterComponent::set_state_(State new_state) {
  ESP_LOGD(TAG, "State: %s -> %s", LOG_STR_ARG(state_to_str(state_)), LOG_STR_ARG(state_to_str(new_state)));
  state_ = new_state;
  state_entered_ms_ = esphome::millis();
}

bool NartisRfMeterComponent::try_rearm_rx_(const char *ctx, uint8_t got_type, int parse_result) {
  // The +300 ms guard leaves room for one more TX->RX turnaround before the
  // RX window (rx_timeout_ms_) would expire, so we never re-arm into a window
  // that can't complete.
  if (rx_parse_retries_ < MAX_RX_PARSE_RETRIES_ &&
      esphome::millis() - state_entered_ms_ + 300 < rx_timeout_ms_) {
    rx_parse_retries_++;
    ESP_LOGW(TAG, "%s: noise frame (type=0x%02X, n=%d) - re-arm RX (try %u/%u)",
             ctx, got_type, parse_result, rx_parse_retries_, MAX_RX_PARSE_RETRIES_);
    start_rx_();
    return true;
  }
  return false;
}

void NartisRfMeterComponent::handle_state_() {
  switch (state_) {
    case State::RSSI_SCAN:
      handle_rssi_scan_();
      break;

    case State::CHANNEL_SELECT:
      handle_channel_select_();
      break;

    case State::PAIR_PROBE_TX:
      handle_pair_probe_tx_();
      break;

    case State::PAIR_PROBE_WAIT_TX_DONE:
      handle_wait_tx_done_(State::PAIR_PROBE_WAIT_RESPONSE);
      break;

    case State::PAIR_PROBE_WAIT_RESPONSE: {
      RxPoll status = poll_rx_();
      if (status == RxPoll::RX_POLL_COMPLETE) {
        uint8_t *const payload = rx_payload_buf_;
        RfFrameType rx_type;
        int n = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, payload, sizeof(rx_payload_buf_), &rx_type);
        // Fall back to raw frame-type byte on parse failure (CRC/length errors
        // from noise-corrupted frames). For the simple 0x06 presence-ack the
        // routing decision only needs the type byte; we don't read the payload.
        const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
        const uint8_t t = (n >= 0) ? static_cast<uint8_t>(rx_type) : raw_type;
        if (t == RX_TYPE_PRESENCE_ACK && n >= 0) {
          // Clean frame - safe to capture the meter address.
          ESP_LOGI(TAG, "Pairing: meter answered probe (0x06)");
          lock_channel_();  // meter replied on active_channel_ - pin it for the session
          capture_meter_address_();
          pair_retry_ = 0;  // reset for the ACK phase
          rx_parse_retries_ = 0;
          set_state_(State::PAIR_ACK_TX);
        } else if (t == RX_TYPE_PRESENCE_ACK && n < 0 &&
                   rx_parse_retries_ < MAX_RX_PARSE_RETRIES_ &&
                   esphome::millis() - state_entered_ms_ + 300 < rx_timeout_ms_) {
          // CRC fail with matching type byte - the address bytes could be
          // corrupted too. Don't learn a poisoned address; re-arm RX and listen
          // for a clean frame (the meter retransmits 0x06 - typically 4-5 ACKs
          // in a single run).
          rx_parse_retries_++;
          ESP_LOGW(TAG, "Pairing: 0x06 with parse fail (n=%d) - re-arm RX for clean frame "
                        "(try %u/%u)", n, rx_parse_retries_, MAX_RX_PARSE_RETRIES_);
          start_rx_();
        } else if (try_rearm_rx_("Pairing probe", t, n)) {
          // Noise frame, not the expected 0x06 - re-armed to listen for the
          // meter's retransmission within the same wait window (it sends an ACK
          // per probe; latency ~250 ms).
        } else {
          ESP_LOGW(TAG, "Pairing: unexpected probe response (type=0x%02X, n=%d)", t, n);
          rx_parse_retries_ = 0;
          set_state_(State::PAIR_PROBE_TX);  // retry TX
        }
      } else if (rx_failed_(status)) {
        ESP_LOGW(TAG, "Pairing: no probe response");
        rx_parse_retries_ = 0;
        set_state_(State::PAIR_PROBE_TX);  // retry (bounded in handler)
      }
      break;
    }

    case State::PAIR_ACK_TX:
      handle_pair_ack_tx_();
      break;

    case State::PAIR_ACK_WAIT_TX_DONE:
      handle_wait_tx_done_(State::PAIR_ACK_WAIT_RESPONSE);
      break;

    case State::PAIR_ACK_WAIT_RESPONSE: {
      RxPoll status = poll_rx_();
      if (status == RxPoll::RX_POLL_COMPLETE) {
        uint8_t *const payload = rx_payload_buf_;
        RfFrameType rx_type;
        int n = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, payload, sizeof(rx_payload_buf_), &rx_type);
        // Only a fully parsed frame (CRC, our meter's address) can move the
        // pairing on; anything else is noise. The raw type byte is used for
        // logging only.
        const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
        const uint8_t t = (n >= 0) ? static_cast<uint8_t>(rx_type) : raw_type;
        if (n >= 0 && t == RX_TYPE_SESSION_SETUP) {
          // SESSION_SETUP - the meter ships the per-pairing data key it assigns
          // this CIU, GCM-encrypted under the factory default key (0x22 x16).
          // We MUST have it before mode-6: mode-6 makes the meter commit the
          // key, and without it every read fails until the next re-pair. If
          // the key can't be extracted, re-send the ACK; the meter repeats
          // the 0x53 (bounded by MAX_PAIR_RETRIES_).
          ESP_LOGI(TAG, "Pairing: SESSION_SETUP received (0x53)");
          rx_parse_retries_ = 0;
          if (install_session_key_(payload, n)) {
            set_state_(State::PAIR_MODE6_TX);
          } else {
            ESP_LOGW(TAG, "Pairing: 0x53 without a usable key - re-sending ACK");
            set_state_(State::PAIR_ACK_TX);
          }
        } else if (n >= 0 && (t == RX_TYPE_REQUEST_ACK || t == RX_TYPE_SHORT_ACK)) {
          // Some meters skip straight to keepalive/ack - treat as paired. Only
          // on a frame that fully parses: a corrupted or foreign 0x40/0x5B
          // would otherwise mark us paired without the 0x53 key.
          ESP_LOGI(TAG, "Pairing: meter ready (0x%02X) - paired", t);
          paired_ = true;
          rx_parse_retries_ = 0;
          set_state_(State::WAKE_BEACON_TX);
        } else if (try_rearm_rx_("Pairing ACK-wait", t, n)) {
          // Noise frame - re-armed to listen once more within the same window.
        } else {
          ESP_LOGW(TAG, "Pairing: unexpected ACK response (type=0x%02X, n=%d)", t, n);
          rx_parse_retries_ = 0;
          set_state_(State::PAIR_ACK_TX);  // retry TX
        }
      } else if (rx_failed_(status)) {
        ESP_LOGW(TAG, "Pairing: no SESSION_SETUP response");
        rx_parse_retries_ = 0;
        set_state_(State::PAIR_ACK_TX);  // retry (bounded in handler)
      }
      break;
    }

    case State::PAIR_MODE6_TX:
      handle_pair_mode6_tx_();
      break;

    case State::PAIR_MODE6_WAIT_TX_DONE:
      handle_wait_tx_done_(State::PAIR_WAIT_READY);
      break;

    case State::PAIR_WAIT_READY: {
      RxPoll status = poll_rx_();
      if (status == RxPoll::RX_POLL_COMPLETE) {
        uint8_t *const payload = rx_payload_buf_;
        RfFrameType rx_type;
        int n = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, payload, sizeof(rx_payload_buf_), &rx_type);
        const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
        const uint8_t t = (n >= 0) ? static_cast<uint8_t>(rx_type) : raw_type;
        // Expected: 0x5B keepalive. Accept type-byte match even on CRC fail.
        // (0x40 short-ack also acceptable - some meters skip keepalive after mode-6.)
        // Left lenient on purpose: every other outcome here (noise, timeout)
        // also proceeds to the wake, and the wake now requires a fully parsed
        // 0x40/0x5B from our meter, so a bad frame here changes nothing.
        if (t == RX_TYPE_REQUEST_ACK || t == RX_TYPE_SHORT_ACK) {
          if (rekey_count_ > 0) {
            ESP_LOGI(TAG, "Re-key confirmed (meter replied 0x%02X) - restarting from the wake", t);
          } else {
            ESP_LOGI(TAG, "Pairing complete (meter replied 0x%02X). Now paired.", t);
          }
          paired_ = true;
          rx_parse_retries_ = 0;
          set_state_(State::WAKE_BEACON_TX);
        } else if (try_rearm_rx_("Pairing keepalive", t, n)) {
          // Noise frame - re-armed to listen once more within the same window.
        } else {
          ESP_LOGW(TAG, "Pairing: gave up keepalive wait (type=0x%02X) - proceeding anyway", t);
          paired_ = true;
          rx_parse_retries_ = 0;
          set_state_(State::WAKE_BEACON_TX);
        }
      } else if (rx_failed_(status)) {
        // Keepalive is the meter's "I'm ready" nudge; if we miss it, still
        // consider pairing done and try the beacon poll (it has its own retry).
        ESP_LOGW(TAG, "Pairing: no keepalive - proceeding to beacon anyway");
        paired_ = true;
        rx_parse_retries_ = 0;
        set_state_(State::WAKE_BEACON_TX);
      }
      break;
    }

    case State::WAKE_BEACON_TX:
      // After a re-delivered 0x43 the meter needs the same settle time as
      // before a closing beacon; an immediate re-beacon gets the same frame.
      if (wake_retry_wait_ && esphome::millis() - state_entered_ms_ < READ_CLOSE_BEACON_DELAY_MS_)
        break;
      wake_retry_wait_ = false;
      handle_beacon_tx_();
      break;

    case State::WAKE_BEACON_WAIT_TX_DONE:
      handle_wait_tx_done_(State::WAKE_WAIT_ACK);
      break;

    case State::WAKE_WAIT_ACK: {
      RxPoll status = poll_rx_();
      if (status == RxPoll::RX_POLL_COMPLETE) {
        ESP_LOGI(TAG, "Beacon response received (%d bytes)", (int) rx_accum_len_);
        uint8_t *const payload = rx_payload_buf_;
        RfFrameType rx_type;
        int payload_len = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, payload, sizeof(rx_payload_buf_), &rx_type);
        const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
        const uint8_t t = (payload_len >= 0) ? static_cast<uint8_t>(rx_type) : raw_type;

        // Awake: 0x40 short-ack, or 0x5B request-ack (the meter is already in a
        // session, e.g. right after a mode-6 confirmation or a previous read).
        // Only a frame that fully parses counts - CRC and OUR meter's address,
        // as in the Linux library. A corrupted frame or one from another
        // device is noise: keep listening or re-send the beacon below.
        if (payload_len >= 0 && (t == RX_TYPE_SHORT_ACK || t == RX_TYPE_REQUEST_ACK)) {
          lock_channel_();  // first contact in an already-paired session - pin the channel
          ESP_LOGI(TAG, "Beacon response OK (type=0x%02X, payload=%d bytes)", t, payload_len);
          if (payload_len > 0) {
            this->log_hex_("Beacon payload", payload, static_cast<size_t>(payload_len));
          }
          rx_parse_retries_ = 0;
          set_state_(State::READ_REQUEST_TX);
        } else if (t == RX_TYPE_SESSION_SETUP && payload_len >= 0) {
          // The meter wants a new session. Re-beaconing does not help: it keeps
          // re-sending 0x53 until the CIU confirms with mode-6.
          begin_rekey_(payload, payload_len);
        } else if (rx_parse_retries_ < MAX_RX_PARSE_RETRIES_) {
          rx_parse_retries_++;
          if (payload_len >= 0) {
            // A valid, decoded frame - just not the 0x40 we expected. The meter
            // already sent its reply and won't retransmit on its own, so
            // re-arming RX is futile - re-send the beacon to prompt a fresh
            // reply within the same session. A 0x43 here is the last data
            // reply of the previous cycle, re-delivered (seen ~30 s after a
            // read): it is never decrypted or stored, and the next beacon
            // waits READ_CLOSE_BEACON_DELAY_MS_ so the meter can settle.
            wake_retry_wait_ = (t == RX_TYPE_DATA);
            ESP_LOGW(TAG, "Beacon response: unexpected frame (type=0x%02X, n=%d) - "
                          "re-sending beacon%s (try %u/%u)",
                     t, payload_len, wake_retry_wait_ ? " after a pause" : "",
                     rx_parse_retries_, MAX_RX_PARSE_RETRIES_);
            set_state_(State::WAKE_BEACON_TX);
          } else if (esphome::millis() - state_entered_ms_ + 300 < rx_timeout_ms_) {
            // Parse failed (CRC/noise) and the RX window still has time: the
            // meter's real reply may still be arriving - keep listening.
            ESP_LOGW(TAG, "Beacon response: noise frame (type=0x%02X, n=%d) - "
                          "re-arm RX (try %u/%u)",
                     t, payload_len, rx_parse_retries_, MAX_RX_PARSE_RETRIES_);
            start_rx_();
          } else {
            // Window exhausted with nothing decodable - re-send the beacon.
            ESP_LOGW(TAG, "Beacon response: no decodable reply (last type=0x%02X) - "
                          "re-sending beacon (try %u/%u)",
                     t, rx_parse_retries_, MAX_RX_PARSE_RETRIES_);
            set_state_(State::WAKE_BEACON_TX);
          }
        } else {
          ESP_LOGW(TAG, "Beacon response: gave up after %u attempts (last type=0x%02X)",
                   rx_parse_retries_, t);
          rx_parse_retries_ = 0;
          set_state_(State::ERROR_RECOVERY);
        }
      } else if (rx_failed_(status)) {
        // No reply at all within the RX window. Re-send the beacon a couple of
        // times within the session before giving up - a single frame lost to RF
        // noise shouldn't fail the whole read cycle.
        if (rx_parse_retries_ < MAX_RX_PARSE_RETRIES_) {
          rx_parse_retries_++;
          ESP_LOGW(TAG, "Beacon RX error/timeout - re-sending beacon (try %u/%u)",
                   rx_parse_retries_, MAX_RX_PARSE_RETRIES_);
          set_state_(State::WAKE_BEACON_TX);
        } else {
          ESP_LOGW(TAG, "Beacon RX error/timeout - gave up after %u attempts", rx_parse_retries_);
          rx_parse_retries_ = 0;
          set_state_(State::ERROR_RECOVERY);
        }
      }
      break;
    }

    case State::READ_REQUEST_TX:
      // A re-send of the same GET is paced; the first send is not.
      if (get_retry_wait_ && esphome::millis() - state_entered_ms_ < GET_RETRY_DELAY_MS_)
        break;
      get_retry_wait_ = false;
      handle_get_tx_();
      break;

    case State::READ_REQUEST_WAIT_TX_DONE:
      handle_wait_tx_done_(State::READ_WAIT_REQUEST_ACK);
      break;

    // Step 1: meter must reply with 0x5B keepalive ("I got your request, hang on").
    // Short 25-byte plain frame.
    case State::READ_WAIT_REQUEST_ACK: {
      RxPoll status = poll_rx_();
      if (status == RxPoll::RX_POLL_COMPLETE) {
        const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
        if (raw_type == RX_TYPE_REQUEST_ACK && validate_control_response_(RX_TYPE_REQUEST_ACK)) {
          ESP_LOGV(TAG, "GET cycle: meter ack'd request (0x5B), requesting data via BEACON");
          retry_count_ = 0;
          set_state_(State::READ_POLL_BEACON_TX);
        } else if (raw_type == RX_TYPE_DATA) {
          // Meter answered the GET directly with data (no keepalive/beacon round-trip
          // needed) - matches genuine captures.
          ESP_LOGV(TAG, "GET cycle: meter answered GET directly with data (0x43)");
          retry_count_ = 0;
          handle_data_response_();
        } else if (!try_session_setup_()) {
          // 0x40 (not ready), a corrupted frame or another device's frame:
          // re-send this GET, within its budget.
          ESP_LOGW(TAG, "GET cycle: unexpected response to get-request (type=0x%02X)", raw_type);
          retry_get_("unexpected reply to the request");
        }
      } else if (rx_failed_(status)) {
        ESP_LOGD(TAG, "GET cycle: no reply yet (start=%u, n=%u) - re-sending",
                 batch_start_idx_, batch_count_);
        retry_get_("request timeout");
      }
      break;
    }

    // Step 2: send BEACON to ask meter to deliver the data.
    // Pace real reads by READ_POLL_BEACON_DELAY_MS_ after RX of 0x5B (priming
    // by PRIMING_POLL_BEACON_DELAY_MS_). The meter uses
    // this time to query its internal OBIS registers and prep the response.
    // Sending the beacon faster than this makes the meter respond with 0x40
    // (cycle-close ack) instead of 0x43 (data response).
    case State::READ_POLL_BEACON_TX: {
      // Fast priming: the throwaway priming GET doesn't need the long data-prep
      // pacing - poll quickly just to engage the meter. Real batches keep 5 s.
      const uint32_t req_beacon_delay =
          session_primed_ ? READ_POLL_BEACON_DELAY_MS_ : PRIMING_POLL_BEACON_DELAY_MS_;
      if (esphome::millis() - state_entered_ms_ < req_beacon_delay) {
        break;
      }
      handle_beacon_tx_();
      break;
    }

    case State::READ_POLL_BEACON_WAIT_TX_DONE:
      handle_wait_tx_done_(State::READ_WAIT_DATA);
      break;

    // Step 3: meter sends 0x43 RESPONSE carrying the data (nested-encrypted body).
    // A 0x40 means "not ready yet": poll again, up to the poll limit, then
    // re-send the request itself (same invoke-id). A batch is never skipped:
    // skipping would let its late answer land on the next batch.
    case State::READ_WAIT_DATA: {
      RxPoll status = poll_rx_();
      const uint8_t max_polls = session_primed_ ? READ_MAX_POLLS_ : PRIMING_MAX_POLL_RETRIES_;
      if (status == RxPoll::RX_POLL_COMPLETE) {
        const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
        if (raw_type == RX_TYPE_DATA) {
          handle_data_response_();
        } else if (raw_type == RX_TYPE_SHORT_ACK && validate_control_response_(RX_TYPE_SHORT_ACK)) {
          retry_count_++;
          if (retry_count_ < max_polls) {
            ESP_LOGD(TAG, "GET cycle: no data yet (0x40) - polling again (%u/%u)", retry_count_, max_polls);
            set_state_(State::READ_POLL_BEACON_TX);
          } else if (!session_primed_) {
            // Priming only needs to engage the meter; it gets 0x40 no-data by
            // design, so declare it primed after a couple of polls.
            ESP_LOGD(TAG, "GET cycle: priming engaged after %u req-beacon(s) - proceeding",
                     retry_count_);
            retry_count_ = 0;
            advance_after_get_();
          } else {
            retry_get_("no data after the poll beacons");
          }
        } else if (!try_session_setup_()) {
          // An unrelated control frame (e.g. 0x5B), a corrupted frame or
          // another device's frame. Must not count as a priming 0x40.
          ESP_LOGW(TAG, "GET cycle: unexpected data response (type=0x%02X)", raw_type);
          retry_get_("invalid or unrelated poll response");
        }
      } else if (rx_failed_(status)) {
        retry_count_++;
        if (retry_count_ < max_polls) {
          ESP_LOGD(TAG, "GET cycle: no data response yet (batch start=%u) - polling again (%u/%u)",
                   batch_start_idx_, retry_count_, max_polls);
          set_state_(State::READ_POLL_BEACON_TX);
        } else {
          retry_get_("no data response");
        }
      }
      break;
    }

    // Step 4: send final BEACON acknowledging we got the data.
    // Pace by ~4500 ms after RX of 0x43 - the meter waits
    // ~4200 ms here. Likely protocol pacing for the meter to settle its
    // state-machine before the cycle-close beacon arrives.
    case State::READ_CLOSE_BEACON_TX:
      if (esphome::millis() - state_entered_ms_ < READ_CLOSE_BEACON_DELAY_MS_) {
        break;
      }
      handle_beacon_tx_();
      break;

    case State::READ_CLOSE_BEACON_WAIT_TX_DONE:
      handle_wait_tx_done_(State::READ_WAIT_CLOSE_ACK);
      break;

    // Step 5: meter closes the GET with a 0x40 short ack - or, as observed on
    // the D101, by repeating the data reply just accepted.
    case State::READ_WAIT_CLOSE_ACK: {
      // poll_rx_ returns COMPLETE before checking its timeout, so enforce the
      // deadline here too: a stream of unrelated frames cannot keep the cycle
      // open. The data of this GET has already been validated and stored.
      if (esphome::millis() - state_entered_ms_ > rx_timeout_ms_) {
        ESP_LOGD(TAG, "GET close: deadline reached, data was received - advancing");
        finish_rx_();
        advance_after_get_();
        break;
      }
      RxPoll status = poll_rx_();
      if (status == RxPoll::RX_POLL_COMPLETE) {
        if (validate_close_response_()) {
          advance_after_get_();
        } else if (!try_session_setup_()) {
          // Not a closing frame: keep listening. state_entered_ms_ is not
          // reset, so noise cannot extend the wait.
          ESP_LOGW(TAG, "GET close: unrelated/invalid frame - keep waiting");
          start_rx_();
        }
      } else if (rx_failed_(status)) {
        // No final ack - data was already received and parsed; treat as soft success.
        ESP_LOGD(TAG, "GET cycle: no final ack, but data was received - advancing anyway");
        advance_after_get_();
      }
      break;
    }

    case State::PUBLISH:
      handle_publish_();
      break;

    case State::ERROR_RECOVERY:
      handle_error_recovery_();
      break;

    default:
      break;
  }
}

/* The stock device's own survey, for reference - this is what the removed
 * Cmt2300aHal::scan_channels() reproduced, and the only record of it now:
 *   per channel: RSSI mode on -> enter RX -> 2 ms settle -> 1 warm-up sample,
 *                then 6 more samples 2 ms apart,
 *                score = (sum_of_6 - max - min) / 4  (trimmed mean of the middle 4),
 *                no absolute threshold - channels are only ranked,
 *                and channel 0's score is computed but never compared, so the
 *                stock device can never select it.
 * The survey below is the component's own: 7 samples, trimmed mean of the
 * middle 5, and every channel eligible. */
void NartisRfMeterComponent::handle_rssi_scan_() {
  if (rssi_scan_ch_ == 0) {
    ESP_LOGD(TAG, "Scanning RSSI on 4 channels...");
  }

  // Survey the channel's RX carrier - the frequency the meter would reply on.
  // The TX carrier is irrelevant here: nothing is transmitted during the scan.
  radio_->set_rx_frequency(channel_rx_hz(rssi_scan_ch_));
  radio_->go_standby();
  radio_->set_rssi_mode(true);  // RSSI-valid mode so get_rssi_dbm() reads real values
  // The survey needs the receiver running, not a receive epoch - nothing is
  // drained here - but begin_rx() is the only way in, and its extra FIFO/flag
  // work is harmless while nothing is listening for a frame.
  //
  // A failure is logged and the sampling runs anyway, which is what the old
  // go_rx() call did by ignoring its own return. Not escalated here on purpose:
  // this score only ever reaches the meter as an advisory channel-quality byte
  // (set_channel_quality) - no channel is actually chosen from it - so a bad
  // reading costs nothing, while inventing a sentinel score would put a made-up
  // number on the air.
  if (!radio_->begin_rx()) {
    ESP_LOGW(TAG, "RSSI scan: could not enter RX on ch%u - its score will be meaningless",
             rssi_scan_ch_);
  }

  // Take 7 readings with 2ms spacing (matching the meter)
  int8_t readings[7];
  for (int i = 0; i < 7; i++) {
    esphome::delay(2);
    readings[i] = radio_->get_rssi_dbm();
  }
  radio_->go_standby();

  int8_t min_r = readings[0], max_r = readings[0];
  int sum = 0;
  for (int i = 0; i < 7; i++) {
    sum += readings[i];
    if (readings[i] < min_r) min_r = readings[i];
    if (readings[i] > max_r) max_r = readings[i];
  }
  rssi_readings_[rssi_scan_ch_] = static_cast<int8_t>((sum - min_r - max_r) / 5);

  ESP_LOGD(TAG, "  CH%d RSSI: %d dBm (trimmed mean of 7)", rssi_scan_ch_, rssi_readings_[rssi_scan_ch_]);

  rssi_scan_ch_++;
  if (rssi_scan_ch_ >= NUM_CHANNELS) {
    radio_->set_rssi_mode(false);  // restore the backend's normal packet-I/O config
    rssi_scan_ch_ = 0;
    set_state_(State::CHANNEL_SELECT);
  }
}

void NartisRfMeterComponent::handle_channel_select_() {
  // The advertised channel index in frame[12] bits 7:6 COMMANDS the meter's
  // reply frequency. The meter answers on that channel's carrier
  // (channel_rx_hz) and the CIU listens there; in alternative-channel mode TX
  // always stays on Ch0/433.82 (the meter's wake freq). So the advertised
  // channel and our RX channel MUST be the SAME index - then the meter replies
  // exactly where we listen. We default to ch2 (434.26, proven), and the hop
  // fallback moves advertised+RX together (hop_channel_).
  channel_locked_ = false;
  channel_hop_count_ = 0;
  if (fix_channel_ >= FIRST_REPLY_CHANNEL && fix_channel_ <= LAST_REPLY_CHANNEL) {
    active_channel_ = static_cast<uint8_t>(fix_channel_);
  } else if (active_channel_ < FIRST_REPLY_CHANNEL || active_channel_ > LAST_REPLY_CHANNEL) {
    active_channel_ = DEFAULT_REPLY_CHANNEL;  // ch2 = 434.26 MHz (most reliable reply freq)
  }
  const uint8_t ch = active_channel_;

  // Advertise the channel we listen on, so the meter replies on our RX freq.
  rf_.set_channel_quality(ch, rssi_readings_[ch]);

  // Program both carriers. channel_tx_hz() is always ch0/433.82 whatever `ch`
  // is, so TX stays on the probe frequency while RX moves to the channel's
  // reply carrier.
  radio_->set_frequency(channel_tx_hz());
  radio_->set_rx_frequency(channel_rx_hz(ch));

  ESP_LOGI(TAG, "Channel: TX %.3f MHz, advertise+RX ch%u (%.3f MHz)%s",
           channel_tx_hz() / 1e6f, ch, active_rx_freq_mhz_(),
           (fix_channel_ >= 0) ? " (fix_channel)" : " (default ch2, hop fallback 1..3)");

  // First contact requires the pairing handshake; once paired this boot we
  // go straight to the beacon/poll cycle.
  if (paired_) {
    set_state_(State::WAKE_BEACON_TX);
  } else {
    pair_retry_ = 0;
    set_state_(State::PAIR_PROBE_TX);
  }
}

bool NartisRfMeterComponent::hop_channel_() {
  if (!channel_hopping_enabled_() || channel_locked_) {
    return false;
  }
  // Reply channels are 1..3 only: 2 -> 3 -> 1 -> 2 ... CH0 is never advertised.
  active_channel_ = (active_channel_ >= LAST_REPLY_CHANNEL)
                        ? FIRST_REPLY_CHANNEL
                        : static_cast<uint8_t>(active_channel_ + 1);
  // Move advertised channel AND RX together: advertising channel N makes the
  // meter reply on channel N's carrier, which is where set_rx_frequency() tunes
  // us. TX is reprogrammed too (a no-op write of ch0/433.82) so a backend that
  // retunes on set_rx_frequency() cannot leave TX off the wake channel.
  radio_->set_frequency(channel_tx_hz());
  radio_->set_rx_frequency(channel_rx_hz(active_channel_));
  rf_.set_channel_quality(active_channel_, rssi_readings_[active_channel_]);
  channel_hop_count_++;
  ESP_LOGI(TAG, "No reply - hopping advertise+RX to channel %u (%.3f MHz), hop %u/%u",
           active_channel_, active_rx_freq_mhz_(), channel_hop_count_, MAX_CHANNEL_HOPS_);
  return true;
}

void NartisRfMeterComponent::lock_channel_() {
  if (!channel_hopping_enabled_() || channel_locked_) {
    return;
  }
  channel_locked_ = true;
  ESP_LOGI(TAG, "Meter replied on channel %u (%.3f MHz) - locking it for this session",
           active_channel_, active_rx_freq_mhz_());
}

float NartisRfMeterComponent::active_rx_freq_mhz_() const {
  // Derived from the single channel table in radio_hal.h rather than from a
  // hand-mirrored copy, so the numbers cannot drift apart from the ones actually
  // programmed into the radio.
  //
  // CORRECTION, flagged rather than slipped in: the two float tables this
  // replaces disagreed with each other about what "RX frequency" meant. The
  // alternative row held the carriers (433.82 / 433.30 / 434.26 / 434.70), but
  // the default row held {434.10, 433.58, 434.54, 434.98} - the CMT2300A's
  // LOCAL OSCILLATOR, which sits one low-IF step (282608 Hz) above the carrier.
  // So in default mode this log line has always printed a frequency ~280 kHz
  // above the one being received. Both modes receive the SAME carrier for a
  // given channel - only the TX carrier differs between them - so there is one
  // number to report, and it is the carrier. This changes a log string only; no
  // register write is affected.
  return channel_rx_hz(active_channel_) / 1e6f;
}

/*
 * Pairing handshake - first-contact sequence with the meter:
 *
 *   CIU -> meter : plain mode-1 probe, payload = "0" + 12-digit meter serial
 *   meter -> CIU : 0x06 (presence ack)
 *   CIU -> meter : encrypted mode-2 ACK, payload = beacon template
 *   meter -> CIU : 0x53 SESSION_SETUP (key blob - not needed by us)
 *   CIU -> meter : plain mode-6, payload = 12-digit meter serial
 *   meter -> CIU : 0x5B keepalive
 *   -> normal beacon/GET poll begins (AES key = meter_serial || salt)
 */

size_t NartisRfMeterComponent::build_pair_probe_payload_(uint8_t *out, size_t max) {
  // 13 ASCII bytes: '0' prefix + 12-digit meter serial.
  if (max < 1 + meter_serial_.size()) return 0;
  out[0] = '0';
  memcpy(out + 1, meter_serial_.c_str(), meter_serial_.size());
  return 1 + meter_serial_.size();
}

void NartisRfMeterComponent::capture_meter_address_() {
  // The meter's 8-byte RF address sits at rx[2..9] of any valid response.
  // Capture it once so the RF layer can filter subsequent traffic to this
  // meter (also helps reject the ambient-noise frames seen on RX).
  if (rx_accum_len_ < RF_RX_ADDR + 8) return;
  RfAddress meter = RfAddress::from_bytes(rx_accum_buf_ + RF_RX_ADDR);
  rf_.set_meter_address(meter);
  uint8_t b[8];
  meter.to_bytes(b);
  char hex_buf[format_hex_pretty_size(ADDR_SIZE)];
  ESP_LOGI(TAG, "Meter address learned: %s", format_hex_pretty_to(hex_buf, b, ADDR_SIZE, '.'));
}

void NartisRfMeterComponent::handle_pair_probe_tx_() {
  // When hopping to acquire the meter's RX channel, allow a larger probe budget
  // (a full sweep of the custom channels + wake-up margin) instead of the plain
  // same-channel retry count.
  const uint8_t probe_budget = channel_hopping_enabled_() ? MAX_CHANNEL_HOPS_ : MAX_PAIR_RETRIES_;
  if (pair_retry_ >= probe_budget) {
    abort_to_idle_("Pairing: no probe answer from meter");
    return;
  }
  // Retry-after-timeout gate (2.3 s) combines with the preceding TX (~200 ms)
  // and RX_TIMEOUT_MS_ (3 s) for a ~5.5 s retry interval, matching the meter.
  // First entry from CHANNEL_SELECT is not gated - the RSSI scan already paced it.
  if (pair_retry_ > 0 &&
      esphome::millis() - state_entered_ms_ < PAIR_RETRY_DELAY_MS_) {
    return;
  }
  // Each unanswered probe hops the RX to the next channel (no-op once locked or
  // when hopping is disabled). TX stays on 433.82 MHz across custom channels.
  if (pair_retry_ > 0) {
    hop_channel_();
  }
  pair_retry_++;
  ESP_LOGI(TAG, "Pairing: sending probe %d/%d for meter '%s'...",
           pair_retry_, MAX_PAIR_RETRIES_, meter_serial_.c_str());

  uint8_t payload[16];
  size_t payload_len = build_pair_probe_payload_(payload, sizeof(payload));
  if (payload_len == 0) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  // Plain mode-1 DATA frame (flags 0x46, marker 0x7A, enc_flag 0).
  // Sequence sourced from data_seq_ (the data sequence counter).
  size_t frame_len = rf_.build_frame(tx_buf_.data(), tx_buf_.size(),
                                     RfFrameType::DATA, data_seq_++,
                                     payload, payload_len);
  if (frame_len == 0 || !transmit_frame_(RfFrameType::DATA, tx_buf_.data(), frame_len)) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  set_state_(State::PAIR_PROBE_WAIT_TX_DONE);
}

void NartisRfMeterComponent::handle_pair_ack_tx_() {
  if (pair_retry_ >= MAX_PAIR_RETRIES_) {
    abort_to_idle_("Pairing: no SESSION_SETUP after ACKs");
    return;
  }
  // First attempt (after RX 0x06): real CIU fires 637 ms later - short settle gate.
  // Retries (after RX timeout): same 2.3 s gate as probe -> ~5.5 s retry interval.
  uint32_t gate = (pair_retry_ == 0) ? PAIR_POST_PROBE_DELAY_MS_ : PAIR_RETRY_DELAY_MS_;
  if (esphome::millis() - state_entered_ms_ < gate) {
    return;
  }
  pair_retry_++;
  ESP_LOGD(TAG, "Pairing: sending encrypted ACK %d/%d...", pair_retry_, MAX_PAIR_RETRIES_);
  uint8_t ack_payload[29];
  size_t payload_len = build_beacon_payload_(ack_payload, sizeof(ack_payload));
  if (payload_len == 0) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  // Encrypted mode-2 ACK frame (flags 0x44). Continues data_seq_ from probe.
  size_t frame_len = rf_.build_frame(tx_buf_.data(), tx_buf_.size(),
                                     RfFrameType::ACK, data_seq_++,
                                     ack_payload, payload_len);
  if (frame_len == 0 || !transmit_frame_(RfFrameType::ACK, tx_buf_.data(), frame_len)) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  set_state_(State::PAIR_ACK_WAIT_TX_DONE);
}

void NartisRfMeterComponent::handle_pair_mode6_tx_() {
  // Pace by ~5.5 s after the meter's 0x53 SESSION_SETUP - the real CIU waits
  // 5629 ms before sending mode-6 (meter is doing key-install internally).
  if (esphome::millis() - state_entered_ms_ < PAIR_POST_SESSION_DELAY_MS_) {
    return;
  }
  ESP_LOGI(TAG, "Pairing: sending mode-6 confirmation...");
  // Plain mode-6 frame (flags 0x00, marker 0x8A). Payload = '0' + 12-digit
  // meter serial (13 B), same as the 0x46 probe.
  uint8_t payload[16];
  size_t payload_len = build_pair_probe_payload_(payload, sizeof(payload));
  if (payload_len == 0) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  // Mode-6 frame (flags 0x00, marker 0x8A). * Sequence sourced from the
  // beacon counter, NOT the data counter. The real CIU sends seq=01 here even
  // though the data counter is at 5. Using the wrong counter = meter rejects
  // the handshake-confirm and stays in SESSION_SETUP retransmit loop.
  size_t frame_len = rf_.build_frame(
      tx_buf_.data(), tx_buf_.size(), RfFrameType::PLAIN_DATA, beacon_seq_++,
      payload, payload_len);
  if (frame_len == 0 || !transmit_frame_(RfFrameType::PLAIN_DATA, tx_buf_.data(), frame_len)) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  set_state_(State::PAIR_MODE6_WAIT_TX_DONE);
}

void NartisRfMeterComponent::handle_beacon_tx_() {
  ESP_LOGD(TAG, "Sending beacon (frame_counter=%u, beacon_seq=%d)...",
           (unsigned) rf_.get_frame_counter(), beacon_seq_);

  uint8_t beacon_payload[29];
  size_t payload_len = build_beacon_payload_(beacon_payload, sizeof(beacon_payload));
  if (payload_len == 0) {
    ESP_LOGE(TAG, "Failed to build beacon payload");
    set_state_(State::ERROR_RECOVERY);
    return;
  }

  ESP_LOGV(TAG, "Beacon payload (%d bytes)", (int) payload_len);
  this->log_hex_("Beacon payload", beacon_payload, payload_len);

  // Mode-3 BEACON shares the beacon_seq_ counter with mode-6 MODE-6.
  size_t frame_len = rf_.build_frame(tx_buf_.data(), tx_buf_.size(),
                                     RfFrameType::BEACON, 0x00, beacon_seq_++,
                                     beacon_payload, payload_len);
  if (frame_len == 0) {
    ESP_LOGE(TAG, "Failed to build beacon frame");
    set_state_(State::ERROR_RECOVERY);
    return;
  }

  if (!transmit_frame_(RfFrameType::BEACON, tx_buf_.data(), frame_len)) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }

  // Pick the right "wait TX done" state based on which beacon we're sending:
  //   WAKE_BEACON_TX        - session wake-up beacon (-> wait 0x40)
  //   READ_POLL_BEACON_TX   - in-cycle beacon fetching data (-> wait 0x43)
  //   READ_CLOSE_BEACON_TX  - in-cycle beacon closing the read (-> wait 0x40)
  switch (state_) {
    case State::READ_POLL_BEACON_TX:
      set_state_(State::READ_POLL_BEACON_WAIT_TX_DONE);
      break;
    case State::READ_CLOSE_BEACON_TX:
      set_state_(State::READ_CLOSE_BEACON_WAIT_TX_DONE);
      break;
    case State::WAKE_BEACON_TX:
    default:
      set_state_(State::WAKE_BEACON_WAIT_TX_DONE);
      break;
  }
}

/* Now a formality, and deliberately kept as one.
 *
 * RadioHal::transmit() blocks until the chip reports the packet sent (or its own
 * ~600 ms cap expires) and parks the chip before returning, and a transmit that
 * did not complete is already reported as `false` by transmit_frame_(), whose
 * every caller goes straight to ERROR_RECOVERY. So by the time this state is
 * entered the transmission is over and there is nothing left to wait for or to
 * poll: this used to read the chip's TX_DONE flag and clear it, and now neither
 * is possible or needed - clearing it is begin_rx()'s job at the start of the
 * next receive epoch.
 *
 * The WAIT_TX_DONE states are kept rather than removed because they are woven
 * through the state machine: seven call sites name them, the state-name logging
 * reads them back, and the pacing gates in the TX handlers are written against
 * state_entered_ms_ of the state that follows them. Collapsing them is a
 * separate change with its own risk; satisfying them trivially is not. */
void NartisRfMeterComponent::handle_wait_tx_done_(State next_state) {
  ESP_LOGD(TAG, "TX complete");
  start_rx_();
  set_state_(next_state);
}


void NartisRfMeterComponent::handle_get_tx_() {
  // If the session is primed AND we've walked past every user sensor, we're
  // done - publish and return to IDLE.
  if (session_primed_ && batch_start_idx_ >= sensors_.size()) {
    set_state_(State::PUBLISH);
    return;
  }
  // A new logical GET takes the next invoke-id; a re-send keeps it, together
  // with the same attribute list, so a late answer to an earlier attempt of
  // THIS GET is still accepted while an answer to an older GET is not.
  if (!get_pending_) {
    get_invoke_id_ = next_get_invoke_id_;
    next_get_invoke_id_ = static_cast<uint8_t>((next_get_invoke_id_ + 1) & 0x0F);
    get_pending_ = true;
    get_retry_count_ = 0;
  }
  retry_count_ = 0;  // poll beacons are counted per request
  ESP_LOGD(TAG, "GET transaction: invoke=%u start=%u attempt=%u/%u", get_invoke_id_,
           batch_start_idx_, get_retry_count_ + 1, GET_REPLY_MAX_RETRIES_);

  // ---- Build the current batch ----
  // Two phases:
  //   Phase 0 (!session_primed_): get-request-NORMAL (c0 01, single OBIS).
  //     Every read cycle starts with this opener before the meter engages the
  //     with-list flow - sending a with-list first leaves it silent (matches
  //     the real CIU). Drives the same keepalive->beacon->data cycle,
  //     so it reuses the GET states below.
  //   Phase 1: user-defined sensors in batches of user_batch_size_ (YAML
  //     `batch_size`). No vendor-init read - we only request configured sensors.
  uint8_t apdu[4 + 10 * DlmsClient::MAX_LIST_ATTRS];
  size_t apdu_len;

  if (!session_primed_) {
    static constexpr ObisCode VENDOR_OBIS{{0x00, 0x00, 0x60, 0x80, 0x03, 0xFF}};
    apdu_len = dlms_.build_get_request_normal(apdu, sizeof(apdu), VENDOR_OBIS, 1, 2, get_invoke_id_);
    batch_count_ = 0;  // priming read - store nothing
    ESP_LOGI(TAG, "GET priming: get-request-normal (c0 01, OBIS 0-0:96.128.3.255) "
                  "- meter requires this before the with-list flow");
  } else {
    // User-defined sensors, up to user_batch_size_ per batch.
    DlmsClient::AttrSpec specs[DlmsClient::MAX_LIST_ATTRS];
    uint8_t spec_count = 0;
    for (uint8_t i = 0; i < user_batch_size_ && batch_start_idx_ + i < sensors_.size(); i++) {
      const auto &s = sensors_[batch_start_idx_ + i];
      specs[i] = {s.class_id, s.obis, s.attr_id};
      spec_count++;
    }
    if (spec_count == 0) {
      // No more sensors - publish and finish the cycle.
      set_state_(State::PUBLISH);
      return;
    }
    ESP_LOGD(TAG, "GET batch: user sensors [%u..%u] (%u attrs)",
             batch_start_idx_, batch_start_idx_ + spec_count - 1, spec_count);
    for (uint8_t i = 0; i < spec_count; i++) {
      ESP_LOGD(TAG, "  [%u] OBIS %u.%u.%u.%u.%u.%u class=%u attr=%u",
               i,
               specs[i].obis.bytes[0], specs[i].obis.bytes[1], specs[i].obis.bytes[2],
               specs[i].obis.bytes[3], specs[i].obis.bytes[4], specs[i].obis.bytes[5],
               specs[i].class_id, specs[i].attr_id);
    }
    batch_count_ = spec_count;
    apdu_len = dlms_.build_get_request_with_list(apdu, sizeof(apdu), specs, spec_count, get_invoke_id_);
  }

  if (apdu_len == 0) {
    // Cannot happen with a valid config; do not skip the batch silently.
    ESP_LOGE(TAG, "Failed to build read request");
    set_state_(State::ERROR_RECOVERY);
    return;
  }

  // Wrap in IEC envelope + AES-GCM encrypt + transmit as mode-2 (0x44).
  if (!tx_dlms_apdu_(apdu, apdu_len)) {
    set_state_(State::ERROR_RECOVERY);
    return;
  }

  set_state_(State::READ_REQUEST_WAIT_TX_DONE);
}

bool NartisRfMeterComponent::tx_dlms_apdu_(const uint8_t *apdu, size_t apdu_len) {
  // Wrap a DLMS APDU in the IEC 62056-47 transport envelope and send it as an
  // ENCRYPTED mode-2 (0x44) frame. Format:
  //   [0..1] version  = 00 01
  //   [2..3] src wPort = 00 66 (CIU client = 102)
  //   [4..5] dst wPort = 00 01 (meter server = 1)
  //   [6..7] length   = APDU length BE
  //   [8..]  DLMS APDU
  // The whole 8+APDU plaintext gets AES-GCM-encrypted inside the 0x44 frame.
  // Sending it plain (mode-1 / 0x46) makes the meter silently drop it -
  // post-pairing the meter only accepts encrypted reads. With up to 10 attrs
  // the APDU reaches 4 + 10*10 = 104 bytes, so 128 is safe.
  uint8_t plain[128];
  if (apdu_len + 8 > sizeof(plain)) {
    ESP_LOGE(TAG, "APDU too large for IEC wrapper buffer");
    return false;
  }
  plain[0] = 0x00; plain[1] = 0x01;             // version
  plain[2] = 0x00; plain[3] = 0x66;             // src wPort = 102
  plain[4] = 0x00; plain[5] = 0x01;             // dst wPort = 1
  plain[6] = static_cast<uint8_t>((apdu_len >> 8) & 0xFF);
  plain[7] = static_cast<uint8_t>(apdu_len & 0xFF);
  memcpy(plain + 8, apdu, apdu_len);
  const size_t plain_len = 8 + apdu_len;

  ESP_LOGV(TAG, "DLMS TX plaintext (%d B = IEC[8] + DLMS[%d])", (int) plain_len, (int) apdu_len);
  this->log_hex_("DLMS TX plaintext", plain, plain_len);

  // Mode-2 encrypted ACK frame - uses data_seq_ (same counter as probe/ACK).
  size_t frame_len = rf_.build_frame(tx_buf_.data(), tx_buf_.size(),
                                     RfFrameType::ACK, data_seq_++,
                                     plain, plain_len);
  if (frame_len == 0) {
    return false;
  }
  return transmit_frame_(RfFrameType::ACK, tx_buf_.data(), frame_len);
}

void NartisRfMeterComponent::handle_data_response_() {
  // Shared 0x43 data-response handling for both READ_WAIT_REQUEST_ACK (meter
  // answered the GET directly) and READ_WAIT_DATA. Parse the response; on
  // success advance to the closing beacon - or straight to the next batch when
  // skip_fin_beacons_ is set. A stale, mismatched or malformed reply re-sends
  // the same GET within its budget; it never skips the batch.
  if (handle_get_response_()) {
    if (skip_fin_beacons_) {
      advance_after_get_();  // experiment: straight to next batch, no closing beacon
    } else {
      set_state_(State::READ_CLOSE_BEACON_TX);  // closing beacon
    }
  } else {
    retry_get_("stale, mismatched or malformed data response");
  }
}

void NartisRfMeterComponent::retry_get_(const char *reason) {
  if (++get_retry_count_ >= GET_REPLY_MAX_RETRIES_) {
    // Ending the cycle here keeps the GET sequence intact: skipping the batch
    // and moving on would let its late answer arrive on the next GET.
    ESP_LOGW(TAG, "GET transaction failed: %s (invoke=%u, start=%u) - ending the cycle without publishing",
             reason, get_invoke_id_, batch_start_idx_);
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  ESP_LOGW(TAG, "GET retry: %s (invoke=%u, start=%u, attempt %u/%u)", reason,
           get_invoke_id_, batch_start_idx_, get_retry_count_ + 1, GET_REPLY_MAX_RETRIES_);
  get_retry_wait_ = true;
  set_state_(State::READ_REQUEST_TX);
}

bool NartisRfMeterComponent::validate_control_response_(uint8_t expected_type) {
  RfFrameType type;
  const int n = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, rx_payload_buf_,
                                sizeof(rx_payload_buf_), &type);
  return n >= 0 && static_cast<uint8_t>(type) == expected_type;
}

bool NartisRfMeterComponent::validate_close_response_() {
  uint8_t *const payload = rx_payload_buf_;
  RfFrameType type;
  const int n = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, payload, sizeof(rx_payload_buf_), &type);
  if (n < 0) return false;
  if (static_cast<uint8_t>(type) == RX_TYPE_SHORT_ACK) {
    ESP_LOGD(TAG, "GET close: short ACK");
    return true;
  }
  if (static_cast<uint8_t>(type) != RX_TYPE_DATA || !get_pending_) return false;

  // The meter usually answers the closing beacon by repeating the reply just
  // accepted. Check its authenticated body belongs to this GET before taking
  // it as closure. peek_nested_plain() leaves the replay counter alone, and
  // nothing is stored: the values were already taken from the first copy.
  const int len = rf_.peek_nested_plain(payload, static_cast<size_t>(n), rx_dlms_buf_, sizeof(rx_dlms_buf_));
  if (len <= 0) return false;
  if (!session_primed_) {
    ESP_LOGD(TAG, "GET close: repeated priming reply (invoke=%u) - discarded", get_invoke_id_);
    return true;  // the priming answer is a throwaway, whatever its form
  }
  uint8_t count = 0;
  if (!dlms_.parse_read_response_list(rx_dlms_buf_, static_cast<size_t>(len), rx_values_,
                                      DlmsClient::MAX_LIST_ATTRS, &count, nullptr,
                                      invoke_id_check_ ? get_invoke_id_ : -1, batch_count_))
    return false;
  ESP_LOGD(TAG, "GET close: repeated data for invoke=%u (%u attrs) - not stored again",
           get_invoke_id_, count);
  return true;
}

bool NartisRfMeterComponent::install_session_key_(const uint8_t *payload, int payload_len) {
  // The 0x53 carries the data key the meter assigns this CIU (= ASCII(meter_SN)
  // + meter-chosen 4-byte suffix), GCM-encrypted under the factory default
  // key. The meter encrypts/decrypts all traffic with THIS key; without it the
  // meter can't read our GETs and replies 0x40 forever.
  uint8_t session_key[AES_KEY_SIZE];
  bool installed = false;
  if (payload_len > 0 &&
      rf_.extract_session_key(payload, static_cast<size_t>(payload_len), session_key)) {
    // Sanity: the embedded 12-byte serial must match our configured meter.
    const bool sn_ok = (meter_serial_.size() >= 12) &&
                       (memcmp(session_key, meter_serial_.c_str(), 12) == 0);
    if (sn_ok) {
      rf_.set_aes_key(session_key);
      installed = true;
      ESP_LOGI(TAG, "Session setup: installed meter-assigned data key (suffix %02X.%02X.%02X.%02X)",
               session_key[12], session_key[13], session_key[14], session_key[15]);
    } else {
      ESP_LOGW(TAG, "Session setup: 0x53 key serial mismatch - keeping current key");
    }
  } else {
    ESP_LOGW(TAG, "Session setup: could not extract data key from 0x53 - keeping current key");
  }
  memset(session_key, 0, sizeof(session_key));
  if (installed) reset_session_counters_();
  return installed;
}

void NartisRfMeterComponent::reset_session_counters_() {
  // A session setup restarts the counters on both sides.
  rf_.set_frame_counter(0);
  rf_.reset_rx_counter();
  rf_.set_last_nested_rx_counter(0);
}

void NartisRfMeterComponent::begin_rekey_(const uint8_t *payload, int payload_len) {
  if (++rekey_count_ > MAX_REKEYS_PER_CYCLE_) {
    ESP_LOGW(TAG, "Meter keeps asking for a new session (0x53) - giving up this cycle after %u re-keys",
             MAX_REKEYS_PER_CYCLE_);
    set_state_(State::ERROR_RECOVERY);
    return;
  }
  ESP_LOGW(TAG, "Meter sent SESSION_SETUP (0x53) mid-cycle - installing key and confirming with "
                "mode-6 (re-key %u/%u, resuming at sensor %u)",
           rekey_count_, MAX_REKEYS_PER_CYCLE_, batch_start_idx_);
  // Mid-read the meter is already in its new session and keeps re-sending
  // 0x53 until mode-6, so confirm even without a usable key (as before).
  if (!install_session_key_(payload, payload_len)) reset_session_counters_();
  // The new session needs its own priming GET and a fresh invoke-id; batches
  // already read stay stored.
  session_primed_ = false;
  get_pending_ = false;
  get_retry_count_ = 0;
  get_retry_wait_ = false;
  wake_retry_wait_ = false;
  retry_count_ = 0;
  rx_parse_retries_ = 0;
  save_pairing_state_();
  // Same confirmation as pairing: PAIR_MODE6_TX waits the meter's key-install
  // time, sends mode-6, then PAIR_WAIT_READY returns to the wake beacon.
  set_state_(State::PAIR_MODE6_TX);
}

bool NartisRfMeterComponent::try_session_setup_() {
  RfFrameType type;
  const int n = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, rx_payload_buf_,
                                sizeof(rx_payload_buf_), &type);
  if (n < 0 || static_cast<uint8_t>(type) != RX_TYPE_SESSION_SETUP) return false;
  begin_rekey_(rx_payload_buf_, n);
  return true;
}

bool NartisRfMeterComponent::handle_get_response_() {
  // Caller (READ_WAIT_DATA case) owns the state transition AFTER this returns.
  // We parse the frame, then walk the multi-result get-response-with-list to
  // pull one DlmsValue per attribute in the batch we just sent. Vendor-init
  // results are parsed-and-discarded; user-batch results are stored into
  // sensors_[batch_start_idx_ + i].last_value.
  if (!get_pending_) return false;
  ESP_LOGD(TAG, "GET response received (%d bytes, batch_count=%u)",
           (int) rx_accum_len_, batch_count_);

  uint8_t *const payload = rx_payload_buf_;
  RfFrameType rx_type;
  int payload_len = rf_.parse_frame(rx_accum_buf_, rx_accum_len_, payload, sizeof(rx_payload_buf_), &rx_type);
  if (payload_len < 0) {
    ESP_LOGW(TAG, "Failed to parse response frame (type=0x%02X, err=%d)",
             rx_accum_len_ > 1 ? rx_accum_buf_[1] : 0, payload_len);
    return false;
  }
  ESP_LOGVV(TAG, "GET payload (%d bytes, type=0x%02X):", payload_len, static_cast<uint8_t>(rx_type));
  this->log_hex_("GET payload", payload, payload_len);

  // For a 0x43 the parse_frame payload is still the nested-encrypted envelope
  // (addr-echo + 01 29 len 00 + counter + ciphertext + tag). Decrypt the inner
  // DLMS APDU with the REPLAY-CHECKED parser (not the diagnostic peek): it
  // rejects any frame whose nested counter is <= the last one we accepted -
  // i.e. a re-delivered 0x43 - and bumps the high-water mark on accept. That
  // alone does NOT say which GET the reply belongs to: a delayed answer to an
  // earlier GET that was never received has a newer counter too. The DLMS
  // invoke-id and result count are checked below for that.
  // The close path receives a same-counter repeat but validates it with the
  // non-mutating peek, so it is not falsely rejected here.
  const uint8_t *dlms_ptr = payload;
  size_t dlms_len = static_cast<size_t>(payload_len);
  uint8_t *const dlms_buf = rx_dlms_buf_;
  const uint8_t raw_type = (rx_accum_len_ > 1) ? rx_accum_buf_[1] : 0;
  if (raw_type == RX_TYPE_DATA) {
    int n = rf_.parse_nested_encrypted(payload, static_cast<size_t>(payload_len),
                                       dlms_buf, sizeof(rx_dlms_buf_));
    if (n == static_cast<int>(RfDataLayer::ParseResult::ERR_REPLAY)) {
      ESP_LOGW(TAG, "0x43 rejected: stale/re-delivered frame (nested counter not newer than "
                    "last accepted) - ignoring so the batch re-sends for a fresh reply");
      return false;
    }
    if (n <= 0) {
      ESP_LOGW(TAG, "0x43 nested decrypt failed (err=%d)", n);
      return false;
    }
    dlms_ptr = dlms_buf;
    dlms_len = static_cast<size_t>(n);
    ESP_LOGVV(TAG, "GET DLMS (%u B):", (unsigned) dlms_len);
    this->log_hex_("GET DLMS", dlms_buf, dlms_len);
  }

  DlmsValue *const values = rx_values_;
  for (uint8_t i = 0; i < DlmsClient::MAX_LIST_ATTRS; i++) values[i].valid = false;

  // Per-attribute COSEM class hints (in batch order) so the parser can render a
  // class-8 (Clock) octet-string as a date-time. Only meaningful for user reads;
  // the priming read is discarded, so it passes no hints.
  uint16_t *const class_ids = rx_class_ids_;
  memset(class_ids, 0, sizeof(rx_class_ids_));
  if (session_primed_) {
    for (uint8_t i = 0; i < batch_count_ && i < DlmsClient::MAX_LIST_ATTRS &&
                        (batch_start_idx_ + i) < sensors_.size(); i++) {
      class_ids[i] = sensors_[batch_start_idx_ + i].class_id;
    }
  }

  uint8_t got_count = 0;
  int resp_invoke = -1;
  if (!session_primed_) {
    // Priming answer: authenticated and fresh (checked above), then thrown
    // away whatever its form - it only engages the meter. Parse it as a
    // normal response only to log the invoke-id echo.
    dlms_.parse_read_response_list(dlms_ptr, dlms_len, values, DlmsClient::MAX_LIST_ATTRS,
                                   &got_count, nullptr, -1, -1, true, &resp_invoke);
    ESP_LOGD(TAG, "GET invoke: sent=%u recv=%d match=%s (priming reply, discarded)", get_invoke_id_,
             resp_invoke, resp_invoke == get_invoke_id_ ? "yes" : "NO");
    retry_count_ = 0;
    return true;
  }

  // User batch: exactly one result per requested attribute (access errors
  // count as invalid slots), and - unless invoke_id_check is off - the
  // invoke-id of THIS GET. Anything else is a stale or unrelated reply.
  const bool ok = dlms_.parse_read_response_list(dlms_ptr, dlms_len, values,
                                                 DlmsClient::MAX_LIST_ATTRS, &got_count, class_ids,
                                                 invoke_id_check_ ? get_invoke_id_ : -1,
                                                 batch_count_, false, &resp_invoke);
  ESP_LOGD(TAG, "GET invoke: sent=%u recv=%d match=%s", get_invoke_id_, resp_invoke,
           resp_invoke == get_invoke_id_ ? "yes" : "NO");
  if (!ok) {
    ESP_LOGW(TAG, "GET response rejected (stale, mismatched or malformed) - re-sending the same GET");
    return false;
  }

  {
    // Reject a value whose DLMS type/len differs from this sensor's last (a new type twice = real change).
    for (uint8_t i = 0; i < got_count && (batch_start_idx_ + i) < sensors_.size(); i++) {
      auto &e = sensors_[batch_start_idx_ + i];
      if (!values[i].has_value() || e.learned_dtype == 0xFF) continue;
      const bool var_len = (e.learned_dtype == 0x09 || e.learned_dtype == 0x0A || e.learned_dtype == 0x0C ||
                            e.learned_dtype == 0x19 || e.learned_dtype == 0x01 || e.learned_dtype == 0x02);
      if (values[i].dtype == e.learned_dtype && (var_len || values[i].raw_len == e.learned_len)) {
        e.pending_dtype = 0xFF;
        continue;
      }
      if (e.pending_dtype == values[i].dtype && e.pending_len == values[i].raw_len) {
        e.learned_dtype = 0xFF;
        e.pending_dtype = 0xFF;
        continue;
      }
      e.pending_dtype = values[i].dtype;
      e.pending_len = values[i].raw_len;
      ESP_LOGW(TAG, "  sensor[%u] dlms_type 0x%02X/%uB != expected 0x%02X/%uB - ignoring, re-sending",
               (unsigned) (batch_start_idx_ + i), values[i].dtype, values[i].raw_len, e.learned_dtype,
               e.learned_len);
      return false;
    }
    // Store each result into the corresponding user-sensor slot.
    for (uint8_t i = 0; i < got_count && (batch_start_idx_ + i) < sensors_.size(); i++) {
      const uint8_t idx = batch_start_idx_ + i;
      const uint8_t *ob = sensors_[idx].obis.bytes;  // OBIS groups A.B.C.D.E.F
      if (values[i].has_value()) {
        sensors_[idx].last_value = values[i];
        if (sensors_[idx].learned_dtype == 0xFF) {
          sensors_[idx].learned_dtype = values[i].dtype;
          sensors_[idx].learned_len = values[i].raw_len;
        }
        ESP_LOGD(TAG, "  sensor[%u] OBIS %u.%u.%u.%u.%u.%u value OK (dlms_type=0x%02X, %u B)",
                 idx, ob[0], ob[1], ob[2], ob[3], ob[4], ob[5],
                 values[i].dtype, values[i].raw_len);
      } else {
        ESP_LOGW(TAG, "  sensor[%u] OBIS %u.%u.%u.%u.%u.%u no value (compound type or parse-fail)",
                 idx, ob[0], ob[1], ob[2], ob[3], ob[4], ob[5]);
      }
    }
    batch_start_idx_ += batch_count_;
  }
  retry_count_ = 0;
  return true;
}

void NartisRfMeterComponent::advance_after_get_() {
  // The current logical GET is done: the next one takes a new invoke-id.
  get_pending_ = false;
  get_retry_count_ = 0;
  get_retry_wait_ = false;
  if (!session_primed_) {
    session_primed_ = true;
    ESP_LOGD(TAG, "Session primed - proceeding to with-list reads");
    save_pairing_state_();
    set_state_(State::READ_REQUEST_TX);
    return;
  }
  if (batch_start_idx_ >= sensors_.size()) {
    set_state_(State::PUBLISH);
  } else {
    set_state_(State::READ_REQUEST_TX);
  }
}

// Convert a CP1251 (Windows-1251) string to UTF-8. The meter encodes textual
// registers (name, model) in CP1251, which Home Assistant would otherwise show
// as mojibake. Bytes < 0x80 are ASCII and pass through unchanged; each high byte
// maps via `table` to its UTF-8 sequence, packed little-endian (1-3 bytes; a 0
// entry drops the byte). `out` must hold up to 3*strlen(in)+1 bytes.
static void cp1251_to_utf8_(char *out, const char *in) {
  static const int table[128] = {
      0x82D0,   0x83D0,   0x9A80E2, 0x93D1,   0x9E80E2, 0xA680E2, 0xA080E2, 0xA180E2, 0xAC82E2, 0xB080E2, 0x89D0,
      0xB980E2, 0x8AD0,   0x8CD0,   0x8BD0,   0x8FD0,   0x92D1,   0x9880E2, 0x9980E2, 0x9C80E2, 0x9D80E2, 0xA280E2,
      0x9380E2, 0x9480E2, 0,        0xA284E2, 0x99D1,   0xBA80E2, 0x9AD1,   0x9CD1,   0x9BD1,   0x9FD1,   0xA0C2,
      0x8ED0,   0x9ED1,   0x88D0,   0xA4C2,   0x90D2,   0xA6C2,   0xA7C2,   0x81D0,   0xA9C2,   0x84D0,   0xABC2,
      0xACC2,   0xADC2,   0xAEC2,   0x87D0,   0xB0C2,   0xB1C2,   0x86D0,   0x96D1,   0x91D2,   0xB5C2,   0xB6C2,
      0xB7C2,   0x91D1,   0x9684E2, 0x94D1,   0xBBC2,   0x98D1,   0x85D0,   0x95D1,   0x97D1,   0x90D0,   0x91D0,
      0x92D0,   0x93D0,   0x94D0,   0x95D0,   0x96D0,   0x97D0,   0x98D0,   0x99D0,   0x9AD0,   0x9BD0,   0x9CD0,
      0x9DD0,   0x9ED0,   0x9FD0,   0xA0D0,   0xA1D0,   0xA2D0,   0xA3D0,   0xA4D0,   0xA5D0,   0xA6D0,   0xA7D0,
      0xA8D0,   0xA9D0,   0xAAD0,   0xABD0,   0xACD0,   0xADD0,   0xAED0,   0xAFD0,   0xB0D0,   0xB1D0,   0xB2D0,
      0xB3D0,   0xB4D0,   0xB5D0,   0xB6D0,   0xB7D0,   0xB8D0,   0xB9D0,   0xBAD0,   0xBBD0,   0xBCD0,   0xBDD0,
      0xBED0,   0xBFD0,   0x80D1,   0x81D1,   0x82D1,   0x83D1,   0x84D1,   0x85D1,   0x86D1,   0x87D1,   0x88D1,
      0x89D1,   0x8AD1,   0x8BD1,   0x8CD1,   0x8DD1,   0x8ED1,   0x8FD1};
  while (*in) {
    if (*in & 0x80) {
      int v = table[(int) (0x7f & *in++)];
      if (!v) continue;
      *out++ = (char) v;
      *out++ = (char) (v >> 8);
      if (v >>= 16)
        *out++ = (char) v;
    } else {
      *out++ = *in++;
    }
  }
  *out = 0;
}

void NartisRfMeterComponent::handle_publish_() {
  const uint32_t session_ms = esphome::millis() - session_start_ms_;
  ESP_LOGI(TAG, "Session with meter: %.1f s (%u ms)", session_ms / 1000.0f, (unsigned) session_ms);

  // Comms with the meter are finished and every TX/RX counter has advanced.
  // Persist them NOW - before publishing - and force an immediate flush to NVS.
  // ESPHome's preferences layer normally defers the flash write up to
  // flash_write_interval (default 60 s); without the forced sync an unexpected
  // reboot during/after publish would lose this cycle's counter advance and
  // lean on FRAME_COUNTER_MARGIN_ to recover. Reaching PUBLISH is a healthy
  // cycle, so clear the re-pair failure streak here too.
  consecutive_read_failures_ = 0;
  save_pairing_state_();
  esphome::global_preferences->sync();  // commit the deferred NVS write right away

  ESP_LOGI(TAG, "Publishing sensor values...");

  for (auto &entry : sensors_) {
    if (!entry.last_value.has_value()) continue;

    const auto dtype = static_cast<DlmsDataType>(entry.last_value.dtype);
    const uint8_t *raw = entry.last_value.raw;
    const size_t rlen = entry.last_value.raw_len;

    // Numeric sensor: one shared converter handles every scalar DLMS type.
    if (entry.sensor) {
      entry.sensor->publish_state(DlmsClient::data_as_float(dtype, raw, rlen));
    }

    // Text sensor: shared converter renders strings/date-time/numerics. The
    // user picks the interpretation by setting obis_class (e.g. 8 = Clock).
    if (entry.text_sensor) {
      char buf[64];
      DlmsClient::data_to_string(dtype, raw, rlen, buf, sizeof(buf));
      char utf8[sizeof(buf) * 3];  // CP1251->UTF-8 expands each byte up to 3x
      cp1251_to_utf8_(utf8, buf);
      entry.text_sensor->publish_state(utf8);
    }
  }

  radio_->go_sleep();
  set_state_(State::IDLE);
  size_t valid = 0;
  for (const auto &entry : sensors_) valid += entry.last_value.has_value() ? 1 : 0;
  if (valid == sensors_.size()) {
    ESP_LOGI(TAG, "Read cycle complete: %u/%u sensor(s) (%.1f s)",
             (unsigned) valid, (unsigned) sensors_.size(), session_ms / 1000.0f);
  } else {
    // Every GET succeeded, but some slots carried an access error, null or an
    // unsupported (compound) value: those sensors keep their previous state.
    ESP_LOGW(TAG, "Read cycle incomplete: %u/%u sensor(s) (%.1f s)",
             (unsigned) valid, (unsigned) sensors_.size(), session_ms / 1000.0f);
  }
}

void NartisRfMeterComponent::handle_error_recovery_() {
  ESP_LOGW(TAG, "Error recovery - resetting radio");
  // finish_rx_() already parks the radio. The explicit interrupt-flag and FIFO
  // clears that used to follow it are gone: both are now part of begin_rx(),
  // which the next cycle runs before it listens for anything, and neither has a
  // caller-visible effect while the chip is parked in standby.
  finish_rx_();
  radio_->go_standby();

  // Soft recovery: sleep the radio, account the failure, and return to IDLE so
  // the next update() retries (re-pairing after MAX_READ_FAILURES_BEFORE_REPAIR_
  // consecutive read failures).
  abort_to_idle_("Error recovery");
}

// Hex dump at VERY_VERBOSE, split into short lines: keeps the stack buffer small
// and stays under the logger's line length limit.
void NartisRfMeterComponent::log_hex_(const char *dir, const uint8_t *data, size_t len) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
  static constexpr size_t CHUNK = 32;
  char hex_buf[format_hex_pretty_size(CHUNK)];
  for (size_t off = 0; off < len; off += CHUNK) {
    size_t n = std::min(CHUNK, len - off);
    ESP_LOGVV(TAG, "%s[%u]: %s", dir, static_cast<unsigned>(off), format_hex_pretty_to(hex_buf, data + off, n, '.'));
  }
#endif
}

bool NartisRfMeterComponent::transmit_frame_(RfFrameType type,
                                             const uint8_t *frame, size_t len) {
  ESP_LOGD(TAG, "TX frame (%d bytes, type=0x%02X):", (int) len, static_cast<uint8_t>(type));
  this->log_hex_("TX", frame, len);
  // One call for all frames - the backend chunks as its FIFO requires, and
  // blocks until the frame is out (AARQ can be ~80-100B after CRC framing,
  // beacons ~60-70B).
  return radio_->transmit(frame, len);
}

void NartisRfMeterComponent::derive_rf_address_() {
  // Explicit full CIU address wins (8 bytes as 16 hex chars). Use this to
  // impersonate the exact CIU a meter is already paired to - a meter typically
  // only answers its paired CIU's address, so a derived/MAC address is ignored.
  if (ciu_address_.size() == 16) {
    uint8_t b[8];
    bool ok = true;
    for (size_t i = 0; i < 8 && ok; i++) {
      auto hexval = [&](char c, bool &good) -> uint8_t {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        good = false;
        return 0;
      };
      b[i] = (hexval(ciu_address_[2 * i], ok) << 4) | hexval(ciu_address_[2 * i + 1], ok);
    }
    if (ok) {
      address_ = RfAddress::from_bytes(b);
      uint8_t out[8];
      address_.to_bytes(out);
      char hex_buf[format_hex_pretty_size(ADDR_SIZE)];
      ESP_LOGI(TAG, "Using explicit CIU address: %s", format_hex_pretty_to(hex_buf, out, ADDR_SIZE, '.'));
      return;
    }
    ESP_LOGW(TAG, "Invalid ciu_address '%s' - falling back to derivation", ciu_address_.c_str());
  }

  uint8_t mac[6];
  // ESPHome's get_mac_address_raw() works on ESP32, ESP8266, RP2040, etc.
  esphome::get_mac_address_raw(mac);
  uint32_t seed = (static_cast<uint32_t>(mac[2]) << 24) |
                  (static_cast<uint32_t>(mac[3]) << 16) |
                  (static_cast<uint32_t>(mac[4]) << 8) |
                  static_cast<uint32_t>(mac[5]);

  if (!ciu_serial_.empty()) {
    address_ = RfAddress::derive(ciu_serial_.c_str(), seed);
  } else {
    // No CIU serial provided: generate pseudo-serial from ESP32 MAC
    char mac_serial[16];
    snprintf(mac_serial, sizeof(mac_serial), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    address_ = RfAddress::derive(mac_serial, seed);
  }

  ESP_LOGI(TAG, "RF address derived: hash=0x%08X (ciu_serial=%s)",
           (unsigned) address_.address_id,
           ciu_serial_.empty() ? "<from MAC>" : ciu_serial_.c_str());
}

size_t NartisRfMeterComponent::build_beacon_payload_(uint8_t *out, size_t max) {
  if (max < 29) return 0;

  // 29-byte beacon payload - a fixed Nartis TLV template with a 6-byte RTC
  // timestamp patched in. Reconstructed byte-for-byte from the meter's beacon
  // address builder. The template is a fixed TLV layout, the "1234" constant,
  // and two hard-coded bytes (0x07,0x04) - NOT from the RF address (the earlier
  // implementation's mistake).
  //
  //   [0..3]   0d fd 0d 04        TLV: tag 0x0dfd, type 0x0d, len 4
  //   [4..7]   "1234"             4-byte payload (the static pairing PIN)
  //   [8..11]  0d fd 0f 02        TLV: tag 0x0dfd, type 0x0f, len 2
  //   [12..13] 07 04              that TLV's 2-byte value
  //   [14..15] 06 6d              i32 high half (constant 0x066d)
  //   [16..21] RTC timestamp      6-byte bit-packed clock (varies per beacon)
  //   [22..24] 04 fd 17           TLV: tag 0x04fd, len/type 0x17
  //   [25..28] 00 00 00 00        subscription bitmask u32 (0 = no subs)
  //
  // NOTE: [12..13] was 02 05 in the original template, which came from a beacon
  // belonging to a different CIU/meter pair. The meter emits 07 04 here, now
  // confirmed correct: with these bytes pairing completes and the meter
  // delivers data end-to-end.
  static constexpr uint8_t BEACON_HEAD[16] = {
      0x0D, 0xFD, 0x0D, 0x04, 0x31, 0x32, 0x33, 0x34,
      0x0D, 0xFD, 0x0F, 0x02, 0x07, 0x04, 0x06, 0x6D};
  static constexpr uint8_t BEACON_TAIL[7] = {0x04, 0xFD, 0x17, 0x00, 0x00, 0x00, 0x00};

  memcpy(out, BEACON_HEAD, sizeof(BEACON_HEAD));
  build_rtc_timestamp_(out + 16);          // [16..21]
  memcpy(out + 22, BEACON_TAIL, sizeof(BEACON_TAIL));

  return 29;
}

void NartisRfMeterComponent::build_rtc_timestamp_(uint8_t *out) {
  // Our assumption:
  // The meter only requires a LIVE, ADVANCING clock here - not the real
  // wall-clock. Confirmed against real-CIU beacons: the field ticks
  // forward each beacon; a frozen/zero value makes the meter keepalive the
  // request but refuse the data (0x40, never 0x43).
  //
  // So we don't depend on NTP/RTC: if a real time source happens to be present
  // we use it, otherwise we synthesize an advancing clock from millis() on top
  // of a fixed base epoch. Either way the timestamp keeps moving, which is all
  // the meter checks.
  static constexpr uint32_t SYNTHETIC_BASE_EPOCH = 1704067200;  // 2024-01-01 00:00:00 UTC
  time_t epoch = ::time(nullptr);
  auto now = esphome::ESPTime::from_epoch_utc(epoch);
  if (!now.is_valid() || now.year < 2024) {
    epoch = static_cast<time_t>(SYNTHETIC_BASE_EPOCH + esphome::millis() / 1000U);
    now = esphome::ESPTime::from_epoch_utc(epoch);
  }

  uint8_t yr  = now.year % 100;
  uint8_t mo  = now.month;
  uint8_t day = now.day_of_month;
  uint8_t hr  = now.hour;
  uint8_t mn  = now.minute;
  uint8_t sec = now.second;
  // The meter's day-of-week is ISO (Mon=1 ... Sun=7). ESPHome day_of_week is 1=Sun ... 7=Sat.
  uint8_t dow = (now.day_of_week == 1) ? 7 : static_cast<uint8_t>(now.day_of_week - 1);

  // 6-byte bit-packing - verified byte-for-byte against real-CIU beacons and
  // the meter's RTC timestamp packing. Beacon payload offset [16..21]:
  //   [0] seconds (6b)
  //   [1] minutes (6b)
  //   [2] hour(5b)  | dow(3b)<<5
  //   [3] day(5b)   | (year & 0x07)<<5
  //   [4] month(4b) | ((year >> 3) & 0x0F)<<4
  //   [5] 0
  out[0] = sec & 0x3F;
  out[1] = mn & 0x3F;
  out[2] = (hr & 0x1F) | ((dow & 0x07) << 5);
  out[3] = (day & 0x1F) | ((yr & 0x07) << 5);
  out[4] = (mo & 0x0F) | (((yr >> 3) & 0x0F) << 4);
  out[5] = 0x00;
}

void NartisRfMeterComponent::start_rx_() {
  rx_accum_len_ = 0;
  rx_expected_len_ = 0;
  rx_tail_wait_ms_ = 0;
  rx_drain_stall_ms_ = 0;

  // Everything the old inline sequence did - park, flip the FIFO back to RX in
  // the one order that works, clear the latched flags, repoint the interrupt mux
  // at the receive threshold, restore the payload-length ceiling, and confirm
  // RFS then RX - now lives in the backend's begin_rx(), together with the
  // comment explaining why that order is load-bearing.
  const bool armed = radio_->begin_rx();

  // rx_active_ is set either way, on purpose. If the radio could not reach RX it
  // reports RX_STATUS_NOT_IN_RX on the very first drain, so the attempt is
  // abandoned through the ordinary fault path - counted, named and logged -
  // rather than being silently indistinguishable from a meter that said nothing.
  rx_active_ = true;
  if (!armed) {
    ESP_LOGW(TAG, "RX could not be armed on ch%u - the next poll will report the fault",
             active_channel_);
    return;
  }

  ESP_LOGD(TAG, "RX started on ch%u (%.3f MHz%s)",
           active_channel_, active_rx_freq_mhz_(), channel_locked_ ? ", locked" : "");
}

NartisRfMeterComponent::RxPoll NartisRfMeterComponent::poll_rx_() {
  if (!rx_active_) return RxPoll::RX_POLL_ERROR;

  uint32_t elapsed = esphome::millis() - state_entered_ms_;

  // Drain whatever the radio has right now (one poll per loop). The status says
  // what a zero return MEANS - the difference between a meter that has not
  // answered yet and a radio that can no longer hear one.
  RxStatus status = RxStatus::RX_STATUS_NO_DATA;
  size_t drained = radio_->drain_rx(rx_accum_buf_ + rx_accum_len_,
                                    MAX_RF_FRAME_SIZE - rx_accum_len_, status);
  if (status != RxStatus::RX_STATUS_DATA && status != RxStatus::RX_STATUS_NO_DATA) {
    // The epoch is over whatever is already in the buffer: an overflow lost the
    // middle of the frame, and the other statuses mean the radio is not
    // listening. Any bytes held are a fragment, so there is nothing to parse and
    // nothing to gain from sitting out the rest of the receive timeout - this
    // attempt was already lost, and the retry path gets the time back.
    radio_error_count_++;
    ESP_LOGW(TAG, "Radio reported %s after %d byte(s) - abandoning this attempt (%u total)",
             LOG_STR_ARG(rx_status_to_string_(status)), (int) rx_accum_len_,
             (unsigned) radio_error_count_);
    finish_rx_();
    return RxPoll::RX_POLL_FAULT;
  }

  if (drained > 0) {
    const bool first_bytes = (rx_accum_len_ == 0);
    rx_accum_len_ += drained;
    rx_drain_stall_ms_ = esphome::millis();  // chunk-drain made progress
    if (first_bytes) {
      ESP_LOGV(TAG, "RX first byte +%u ms (meter reply latency)",
               (unsigned) (esphome::millis() - state_entered_ms_));
    }
    ESP_LOGVV(TAG, "RX drained +%d bytes (total %d)", (int) drained, (int) rx_accum_len_);
  } else if (rx_drain_stall_ms_ == 0 && rx_accum_len_ > 0) {
    // First bytes already in (via an earlier loop) but this poll drained none:
    // arm the stall window from now so the timeout below has a reference.
    rx_drain_stall_ms_ = esphome::millis();
  }

  // Extract expected length from first byte once we have it.
  if (rx_accum_len_ >= 1 && rx_expected_len_ == 0) {
    rx_expected_len_ = static_cast<size_t>(rx_accum_buf_[0]) + 1;
    if (rx_expected_len_ > MAX_RF_FRAME_SIZE) {
      ESP_LOGW(TAG, "RX frame too large: %d bytes", (int) rx_expected_len_);
      finish_rx_();
      return RxPoll::RX_POLL_ERROR;
    }
    ESP_LOGVV(TAG, "RX expecting %d bytes total", (int) rx_expected_len_);
  }

  // Tail read: a run shorter than the backend's drain granularity never raises
  // its threshold signal, so drain_rx() can't fetch it. Once only that
  // sub-threshold tail remains, read it directly by length after a brief wait so
  // those bytes have arrived. A backend whose FIFO reports an exact count sets
  // rx_chunk_size() to 1, and this branch then never fires.
  if (rx_expected_len_ > 0 && rx_accum_len_ < rx_expected_len_) {
    size_t remaining = rx_expected_len_ - rx_accum_len_;
    if (remaining < radio_->rx_chunk_size()) {
      if (rx_tail_wait_ms_ == 0) {
        rx_tail_wait_ms_ = esphome::millis();
      } else if (esphome::millis() - rx_tail_wait_ms_ >= RX_TAIL_WAIT_MS_) {
        rx_accum_len_ += radio_->read_rx_exact(rx_accum_buf_ + rx_accum_len_, remaining);
      }
    } else if (drained == 0 && rx_drain_stall_ms_ != 0 &&
               esphome::millis() - rx_drain_stall_ms_ >= RX_DRAIN_STALL_MS_) {
      // A full chunk is still owed but the drain has found nothing for
      // RX_DRAIN_STALL_MS_: on the CMT2300A the chip finished receiving and
      // de-asserted RX_FIFO_TH with the remainder still unread (the 45/66,
      // 75/93 stall). Those bytes are sitting in the 64 B FIFO - read them
      // directly by length. CRC downstream rejects it if sync was truly lost.
      ESP_LOGD(TAG, "RX drain stalled at %d/%d - reading %d remaining from FIFO",
               (int) rx_accum_len_, (int) rx_expected_len_, (int) remaining);
      rx_accum_len_ += radio_->read_rx_exact(rx_accum_buf_ + rx_accum_len_, remaining);
    }
  }

  if (rx_expected_len_ > 0 && rx_accum_len_ >= rx_expected_len_) {
    // Trim to expected length (last chunk may have extra bytes)
    rx_accum_len_ = rx_expected_len_;
    ESP_LOGVV(TAG, "RX complete: %d bytes", (int) rx_accum_len_);
    this->log_hex_("RX", rx_accum_buf_, rx_accum_len_);

    // A frame another CIU (the meter's own display, a second reader) sent to
    // the meter: same channels, same format, and before the meter address is
    // learned nothing else filters it. It is neither ours nor the meter's
    // reply, so it must not use up the caller's re-arm/retry budget - drop it
    // and keep listening. The window still ends at the caller's timeout
    // (state_entered_ms_ is untouched), so constant display traffic cannot
    // hold us here.
    if (rf_.is_ciu_frame(rx_accum_buf_, rx_accum_len_)) {
      foreign_ciu_frames_++;
      char sender[format_hex_pretty_size(RF_TX_ADDR_LEN)];
      format_hex_pretty_to(sender, rx_accum_buf_ + RF_TX_ADDR, RF_TX_ADDR_LEN, '.');
      if (foreign_ciu_frames_ == 1) {
        ESP_LOGW(TAG, "Another display/reader (CIU %s) is talking to the meter - ignoring its "
                      "frames; the meter may be busy with it", sender);
      }
      ESP_LOGD(TAG, "Ignored CIU frame type=0x%02X from %s (%u this cycle) - still listening",
               rx_accum_buf_[RF_TX_FLAGS], sender, (unsigned) foreign_ciu_frames_);
      finish_rx_();
      start_rx_();
      return RxPoll::RX_POLL_IN_PROGRESS;
    }

    // Peek-decode for the log: if the frame contains an encrypted body, run
    // the parser non-destructively and dump the decrypted plaintext. This is
    // diagnostic only - the calling state handler re-parses separately. We
    // accept any parse_frame result here (CRC fail, decrypt fail, etc.) and
    // just print what came out.
    if (rx_accum_len_ > 1) {
      uint8_t *const peek_buf = rx_payload_buf_;
      RfFrameType peek_type;
      int peek_len = rf_.parse_frame(rx_accum_buf_, rx_accum_len_,
                                     peek_buf, sizeof(rx_payload_buf_), &peek_type);
      const uint8_t raw_type = rx_accum_buf_[1];
      if (peek_len > 0) {
        ESP_LOGV(TAG, "RX decoded (type=0x%02X, %d B plain%s)",
                 raw_type, peek_len,
                 (raw_type == RX_TYPE_DATA || raw_type == RX_TYPE_SESSION_SETUP) ? " - nested-decrypted" : "");
        this->log_hex_("RX decoded", peek_buf, peek_len);
        // Third line: for 0x43 the outer payload still wraps a nested-encrypted
        // DLMS APDU - decrypt it (non-mutating peek) and dump the inner plaintext.
        if (raw_type == RX_TYPE_DATA) {
          uint8_t *const dlms_buf = rx_dlms_buf_;
          int dlms_len = rf_.peek_nested_plain(peek_buf, peek_len, dlms_buf, sizeof(rx_dlms_buf_));
          if (dlms_len > 0) {
            ESP_LOGV(TAG, "RX DLMS (%d B)", dlms_len);
            this->log_hex_("RX DLMS", dlms_buf, dlms_len);
          } else {
            ESP_LOGW(TAG, "RX DLMS: nested decrypt failed (err=%d)", dlms_len);
          }
        }
      } else if (peek_len < 0) {
        ESP_LOGW(TAG, "RX decode failed (type=0x%02X, err=%d)", raw_type, peek_len);
      }
    }

    finish_rx_();
    return RxPoll::RX_POLL_COMPLETE;
  }

  if (rx_accum_len_ >= MAX_RF_FRAME_SIZE) {
    ESP_LOGW(TAG, "RX buffer overflow (%d bytes)", (int) rx_accum_len_);
    finish_rx_();
    return RxPoll::RX_POLL_ERROR;
  }

  // Check timeout. In the steady-state GET reply waits, use a short timeout so a
  // request dropped in the meter's post-TX deaf window re-sends fast instead of
  // stalling 3 s - but only until the first byte lands; once a reply has started
  // the full RX_TIMEOUT_MS_ governs completion so a large frame isn't aborted.
  uint32_t reply_timeout = rx_timeout_ms_;
  if (rx_accum_len_ == 0 &&
      (state_ == State::READ_WAIT_REQUEST_ACK || state_ == State::READ_WAIT_DATA ||
       state_ == State::READ_WAIT_CLOSE_ACK)) {
    reply_timeout = rx_reply_timeout_ms_;
  }
  if (elapsed > reply_timeout) {
    if (rx_accum_len_ > 0) {
      ESP_LOGW(TAG, "RX timeout (%d/%d bytes received in %dms)",
               (int) rx_accum_len_, (int) rx_expected_len_, (int) elapsed);
      this->log_hex_("RX partial", rx_accum_buf_, rx_accum_len_);
    } else {
      ESP_LOGW(TAG, "RX timeout (0/%d bytes received in %dms)",
               (int) rx_expected_len_, (int) elapsed);
    }
    // Peak RSSI across the window, where the backend tracks it: a peak far above the
    // noise floor with zero bytes means the meter answered but we could not lock
    // onto it (frequency/sync), while a flat floor means it never transmitted.
    const int8_t peak = radio_->rx_peak_rssi_dbm();
    if (peak != RadioHal::RSSI_UNKNOWN) {
      ESP_LOGW(TAG, "RX window peak RSSI: %d dBm", (int) peak);
    }
    finish_rx_();
    return RxPoll::RX_POLL_ERROR;
  }

  return RxPoll::RX_POLL_IN_PROGRESS;
}

// Spelled out rather than printed as a number: these lines are what a user
// pastes into a bug report, and "radio no longer in RX" tells them to look at
// the wiring and the loop rate where "status 4" tells them nothing.
const LogString *NartisRfMeterComponent::rx_status_to_string_(RxStatus status) {
  switch (status) {
    case RxStatus::RX_STATUS_DATA:
      return LOG_STR("data");
    case RxStatus::RX_STATUS_NO_DATA:
      return LOG_STR("no data yet");
    case RxStatus::RX_STATUS_OVERFLOW:
      return LOG_STR("RX FIFO overflow");
    case RxStatus::RX_STATUS_IO_ERROR:
      return LOG_STR("SPI I/O error");
    case RxStatus::RX_STATUS_NOT_IN_RX:
      return LOG_STR("radio no longer in RX");
    default:
      return LOG_STR("UNKNOWN");
  }
}

void NartisRfMeterComponent::finish_rx_() {
  if (!rx_active_) return;

  // Parking ends the epoch. The interrupt-flag clear that used to follow is
  // begin_rx()'s job now: clearing at the START of the next epoch is what makes
  // the guarantee "the first flag seen belongs to this epoch" true, where
  // clearing at the end of the previous one left a window.
  radio_->go_standby();

  rx_active_ = false;
}

}  // namespace esphome::nartis_rf_meter
