/*
 * Nartis RF Meter - ESPHome Component
 *
 * Top-level orchestrator that ties together:
 *   Layer 1: RadioHal backend (SPI, registers, state machine) - radio_hal.h
 *   Layer 2: RF Data (framing, CRC-16/DNP, AES-128-GCM, channels)
 *   Layer 3: DLMS Client (proprietary read request/response)
 *
 * Implements a non-blocking state machine in loop() that performs:
 *   RSSI scan -> Channel select -> Beacon -> GET (xN) + ACK -> Publish
 * No separate AARQ/AARE - the meter uses a proprietary per-request format.
 */

#pragma once

#include "esphome/core/component.h"
#include "esphome/core/log.h"  // LogString, for the state/status log helpers
#include "esphome/core/preferences.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/button/button.h"

#include "radio_hal.h"
#include "rf_data.h"
#include "dlms_client.h"
#include "helpers.h"

#include <array>
#include <vector>
#include <string>

namespace esphome::nartis_rf_meter {

/// Pairing state persisted to NVS so a reboot can resume an established
/// session without re-running the handshake. Plain-old-data, byte-packed so
/// the layout is stable across builds (bump kNvsStateVersion if it changes).
struct NvsPairingState {
  uint32_t version;                 // kNvsStateVersion; mismatch => ignore blob
  uint8_t  aes_key[AES_KEY_SIZE];   // meter-assigned data key (ASCII(SN)[12] + suffix[4])
  uint8_t  meter_addr[8];           // learned meter RF address (RX filter)
  uint8_t  ciu_addr[8];             // our own RF address at pair time; mismatch => identity changed, re-pair
  uint32_t frame_counter;           // last TX GCM counter used (rf_)
  uint32_t last_rx_counter;         // RX replay counter
  uint32_t last_nested_rx_counter;  // nested-RX replay counter
  uint8_t  data_seq;                // mode-1/2 TX sequence
  uint8_t  beacon_seq;              // mode-3/6 TX sequence
  uint8_t  paired;                  // 1 => a valid session was saved
  uint8_t  _pad;                    // keep the struct an even size
} __attribute__((packed));

struct SensorEntry {
  esphome::sensor::Sensor *sensor{nullptr};
  esphome::text_sensor::TextSensor *text_sensor{nullptr};
  ObisCode obis{};
  uint16_t class_id{3};   // Default: Register
  uint8_t attr_id{2};     // Default: value
  DlmsValue last_value{};
  uint8_t learned_dtype{0xFF};  // type/len of last accepted value (pending_* = candidate new type)
  uint8_t learned_len{0};
  uint8_t pending_dtype{0xFF};
  uint8_t pending_len{0};
};

class NartisRfMeterComponent : public esphome::PollingComponent {
 public:
  NartisRfMeterComponent() = default;

  void setup() override;
  void dump_config() override;
  void update() override;
  void loop() override;
  float get_setup_priority() const override { return esphome::setup_priority::DATA; }

  /// The radio backend, already constructed and wired by code generation. The
  /// component only ever sees the RadioHal interface, so which chip is on the
  /// board is a YAML decision - and no CMT2300A register name is in scope here.
  void set_radio(RadioHal *radio) { radio_ = radio; }

  /// Set the 12-digit meter serial (printed on the meter nameplate).
  void set_meter_serial(const std::string &s);
  void set_ciu_serial(const std::string &s) { ciu_serial_ = s; }
  /// Set the full 8-byte CIU RF address as 16 hex chars (e.g. "CD2C0000026B5025").
  /// Overrides serial/MAC derivation - use to impersonate a paired CIU exactly.
  void set_ciu_address(const std::string &hex) { ciu_address_ = hex; }

  /// Pin the meter reply channel (1..3), bypassing the RSSI auto-scan.
  /// CIU->meter TX is always on CH0/433.82 MHz regardless of this setting.
  /// Channel 0 is not a valid reply channel and is mapped to the default (2).
  void set_fix_channel(uint8_t ch) {
    fix_channel_ = (ch >= FIRST_REPLY_CHANNEL && ch <= LAST_REPLY_CHANNEL)
                       ? static_cast<int8_t>(ch)
                       : static_cast<int8_t>(DEFAULT_REPLY_CHANNEL);
  }

  /// Use the alternative channel mode instead of the default channel grid: TX
  /// stays on ch0/433.82 (the meter's wake frequency) while RX follows the
  /// advertised channel's carrier. Those carriers are the meter's
  /// actually-observed reply frequencies, so a 100 kHz + AFC RX can capture
  /// them; in the default mode TX hops with RX and the meter is 97..278 kHz off
  /// and missed. Default: default mode. Enabling this also enables RX
  /// channel-hop acquisition (see channel_hopping_enabled_).
  ///
  /// The radio is not told about this flag: it only ever receives carriers in Hz
  /// from channel_tx_hz()/channel_rx_hz() (radio_hal.h), which is where the two
  /// modes differ.
  /// DEPRECATED: TX is now always CH0/433.82; the flag no longer changes carriers.
  void set_use_alternative_channels(bool enable) { use_alternative_channels_ = enable; }

  /// User-defined OBIS attributes read per get-request-with-list (1..10). Larger
  /// batches mean fewer cycles but bigger 0x43 responses. Default 1.
  void set_batch_size(uint8_t n) { user_batch_size_ = (n < 1) ? 1 : n; }

  /// EXPERIMENT: skip the closing ("FIN") beacon after each GET response and go
  /// straight to the next batch. Saves ~4.5 s per batch. Default off.
  void set_skip_fin_beacons(bool enable) { skip_fin_beacons_ = enable; }

  /// Reject a GET response whose DLMS invoke-id does not echo the request's.
  /// The Nartis meter echoes it (verified on hardware); turn this off only for
  /// a meter that does not, in which case the id is logged but not checked.
  /// Default on.
  void set_invoke_id_check(bool enable) { invoke_id_check_ = enable; }

  /// General RX wait before declaring "no response" (ms). Governs pairing waits
  /// and frame completion once a reply has started. Default 3000.
  void set_rx_timeout_ms(uint32_t ms) { rx_timeout_ms_ = ms; }

  /// Short RX wait for the steady-state GET reply states, applied only until the
  /// first byte arrives - a request dropped in the meter's post-TX deaf window
  /// re-sends after this instead of stalling the full rx_timeout. Default 900.
  void set_rx_reply_timeout_ms(uint32_t ms) { rx_reply_timeout_ms_ = ms; }

  void register_sensor(esphome::sensor::Sensor *s, const ObisCode &obis,
                       uint16_t class_id, uint8_t attr_id);
  void register_text_sensor(esphome::text_sensor::TextSensor *s, const ObisCode &obis,
                            uint16_t class_id, uint8_t attr_id);

  /// Request a fresh pairing handshake from outside (e.g. a Home Assistant
  /// button). Safe at any time: the in-flight cycle is allowed to finish, then
  /// the saved session is dropped and re-pairing starts on the next idle loop -
  /// it never interrupts active communication.
  void request_repair();

  /// Request one immediate read cycle from outside (e.g. a Home Assistant
  /// button) - the same thing the periodic update() does, on demand. Safe at
  /// any time: the in-flight cycle is allowed to finish, then a fresh cycle
  /// starts on the next idle loop - it never interrupts active communication
  /// and never touches the pairing session.
  void request_read_now();

  // State machine (public for logging helper).
  enum class State : uint8_t {
    NOT_INITIALIZED,
    IDLE,
    // Channel scan
    RSSI_SCAN,
    CHANNEL_SELECT,
    // First-time pairing handshake (only when not yet paired this boot)
    //   probe (plain, meter serial) -> 0x06 -> ACK (enc) -> 0x53 -> mode-6 (plain) -> keepalive
    PAIR_PROBE_TX,
    PAIR_PROBE_WAIT_TX_DONE,
    PAIR_PROBE_WAIT_RESPONSE,
    PAIR_ACK_TX,
    PAIR_ACK_WAIT_TX_DONE,
    PAIR_ACK_WAIT_RESPONSE,
    PAIR_MODE6_TX,
    PAIR_MODE6_WAIT_TX_DONE,
    PAIR_WAIT_READY,              // expect RX 0x5B/0x40 = meter ready
    // Wake beacon - opens the session before reading.
    WAKE_BEACON_TX,
    WAKE_BEACON_WAIT_TX_DONE,
    WAKE_WAIT_ACK,                // expect RX 0x40 short ack
    // Data-read cycle: REQUEST -> POLL -> CLOSE, each TX / WAIT_TX_DONE / WAIT_<reply>.
    READ_REQUEST_TX,              // TX 0x44 encrypted get-request (IEC+DLMS payload)
    READ_REQUEST_WAIT_TX_DONE,
    READ_WAIT_REQUEST_ACK,        // expect RX 0x5B = "got request, preparing data" (may jump to 0x43)
    READ_POLL_BEACON_TX,          // TX 0x08 beacon to fetch the prepared data
    READ_POLL_BEACON_WAIT_TX_DONE,
    READ_WAIT_DATA,               // expect RX 0x43 with the actual data response
    READ_CLOSE_BEACON_TX,         // TX 0x08 beacon to acknowledge/close
    READ_CLOSE_BEACON_WAIT_TX_DONE,
    READ_WAIT_CLOSE_ACK,          // expect RX 0x40 short ack - cycle complete
    // Publish results
    PUBLISH,
    // Error recovery
    ERROR_RECOVERY,
  };

 protected:

  void setup_continue_();
  void set_state_(State new_state);
  void handle_state_();

  /// In a pairing WAIT_RESPONSE state, if a noise/unexpected frame arrived but
  /// parse-retries and the RX window both have budget left, re-arm the receiver
  /// to listen for the meter's (re)transmission. Returns true if it re-armed
  /// (caller should stop), false if the budget is exhausted (caller falls
  /// through to its give-up branch). `ctx`/`got_type`/`parse_result` are for
  /// logging only.
  bool try_rearm_rx_(const char *ctx, uint8_t got_type, int parse_result);

  /// Kick off one pairing/read cycle. Called from update() whenever IDLE.
  /// Always starts at RSSI scan -> channel select; the pair-vs-read branch then
  /// happens in handle_channel_select_() based on paired_.
  void start_cycle_();
  /// Soft-recover from a failed cycle: stop RX, sleep the radio, reset DLMS,
  /// account the failure, and return to IDLE so the next update() retries.
  void abort_to_idle_(const char *reason);
  /// Account one cycle outcome toward the re-pair counter. A read-phase failure
  /// (while paired_) increments the counter; MAX_READ_FAILURES_BEFORE_REPAIR_
  /// consecutive failures drop the pairing via reset_pairing_state_().
  void note_cycle_failure_();
  /// Tear down the current pairing so the next cycle re-pairs from scratch:
  /// clears paired_/session_primed_, restores the bootstrap AES key, and resets
  /// the RF frame counters and TX sequence counters to fresh-pairing values.
  /// Also clears the persisted NVS blob so a reboot doesn't restore it.
  void reset_pairing_state_();

  /// Restore a previously-saved session (key, counters, meter address, paired_)
  /// from NVS. The TX frame counter is skipped ahead by FRAME_COUNTER_MARGIN_ to
  /// cover increments used but not yet saved before a crash. session_primed_ is
  /// intentionally left false so the next cycle re-sends the priming get-request.
  void load_pairing_state_();
  /// Persist the current session to NVS. Called whenever the session advances
  /// (priming done, cycle published) or is torn down.
  void save_pairing_state_();

  void handle_rssi_scan_();
  void handle_channel_select_();

  /* RX channel-hop acquisition.
   * The meter's reply carrier is stable WITHIN a session but wanders up to
   * ~650 kHz BETWEEN sessions, landing 97..278 kHz off the default RX presets.
   * When enabled, we walk the RX channels on each unanswered probe and LOCK
   * onto whichever channel first yields a reply, for the rest of the session.
   *
   * Active whenever no channel is pinned (fix_channel < 0), independent of
   * which channel table is in use. Hops move RX only - TX stays on Ch0/433.82,
   * the meter's wake frequency - so it's safe for both the default presets
   * and the custom presets.
   */
  bool channel_hopping_enabled_() const { return fix_channel_ < 0; }
  /// Advance RX to the next channel before a retry probe. No-op if hopping is
  /// disabled or the channel is already locked. Returns true if it hopped.
  bool hop_channel_();
  /// Pin the current channel for the rest of the session (meter answered on it).
  void lock_channel_();
  /// RX centre frequency (MHz) of the currently-programmed channel, for logging.
  float active_rx_freq_mhz_() const;
  void handle_pair_probe_tx_();
  void handle_pair_ack_tx_();
  void handle_pair_mode6_tx_();
  size_t build_pair_probe_payload_(uint8_t *out, size_t max);
  void capture_meter_address_();
  void handle_beacon_tx_();
  void handle_wait_tx_done_(State next_state);
  /// Wrap a DLMS APDU in the IEC 62056-47 envelope and transmit it as an
  /// encrypted mode-2 (0x44) frame. Shared by the priming and with-list GETs.
  bool tx_dlms_apdu_(const uint8_t *apdu, size_t apdu_len);
  void handle_get_tx_();
  bool handle_get_response_();   // returns false if the response could not be parsed
  void handle_data_response_();  // shared 0x43 data-response handling for both GET wait states
  /// Count one failed attempt of the current logical GET and re-send it (same
  /// invoke-id and attribute list) after GET_RETRY_DELAY_MS_; when the budget
  /// is spent, end the cycle without publishing.
  void retry_get_(const char *reason);
  /// True if the received frame parses (CRC, address) and has the given type.
  bool validate_control_response_(uint8_t expected_type);
  /// True if the received frame closes the current GET: a valid 0x40, or an
  /// authenticated repeat of the reply just accepted (same invoke-id and
  /// count). Never stores values and never moves the replay counter.
  bool validate_close_response_();
  /// The meter sent a valid SESSION_SETUP (0x53) during a read: install its
  /// key, reset counters and confirm with mode-6, then restart from the wake
  /// with a new priming GET, keeping the batches already read. Bounded by
  /// MAX_REKEYS_PER_CYCLE_.
  void begin_rekey_(const uint8_t *payload, int payload_len);
  /// If the frame just received is a valid (CRC/address) 0x53, start the
  /// re-key and return true; otherwise leave the state alone and return false.
  bool try_session_setup_();
  /// Install the data key carried by a 0x53 when it can be extracted and its
  /// serial prefix matches, and reset the RF counters. Returns false (and
  /// changes nothing) otherwise. Shared by pairing and mid-read re-key.
  bool install_session_key_(const uint8_t *payload, int payload_len);
  void reset_session_counters_();
  void advance_after_get_();
  void handle_publish_();
  void handle_error_recovery_();

  bool transmit_frame_(RfFrameType type, const uint8_t *payload, size_t len);
  void log_hex_(const char *dir, const uint8_t *data, size_t len);

  /* Outcome of one poll_rx_() call.
   *
   * Renamed from RxStatus (its values from IN_PROGRESS/COMPLETE/ERROR) when
   * RadioHal arrived: RadioHal::RxStatus is what the radio reports about the
   * FIFO, this is what the component concludes about the frame, and two
   * same-named types in one scope - one of them a class member that would win
   * every unqualified lookup inside this class - is a trap, not a convenience.
   * The sibling component calls its equivalent RxPoll too. */
  enum class RxPoll : uint8_t {
    RX_POLL_IN_PROGRESS,  // partial frame, keep draining
    RX_POLL_COMPLETE,     // hand the buffer to the parse step
    RX_POLL_ERROR,        // the exchange failed: timeout, oversized frame, buffer overrun
    RX_POLL_FAULT,        // the RADIO reported a fault; it is named in the log at that moment
  };

  /// Both ways an attempt can end badly. The callers treat them alike - abandon
  /// this attempt and retry - but they are counted and logged apart, because
  /// RX_POLL_ERROR says something about the link or the meter and RX_POLL_FAULT
  /// says something about the board.
  static bool rx_failed_(RxPoll p) { return p == RxPoll::RX_POLL_ERROR || p == RxPoll::RX_POLL_FAULT; }

  /// Open a receive epoch on the radio and reset the accumulation state.
  void start_rx_();

  /// Poll for incoming data. Drains the radio's FIFO into the accumulation buffer.
  RxPoll poll_rx_();

  /// Stop RX: park the radio and clear state.
  void finish_rx_();

  static const LogString *rx_status_to_string_(RxStatus status);

  RadioHal *radio_{nullptr};
  RfDataLayer rf_;
  DlmsClient dlms_;

  /// Derive RF address from CIU serial (or ESP32 MAC if not set).
  /// Called during setup().
  void derive_rf_address_();

  /// Build 29-byte beacon payload matching the meter's beacon address builder.
  size_t build_beacon_payload_(uint8_t *out, size_t max);

  /// Pack current time into 6-byte bit-packed RTC timestamp.
  void build_rtc_timestamp_(uint8_t *out);

  std::string meter_serial_;
  std::string ciu_serial_;  // empty = use ESP32 MAC address
  std::string ciu_address_; // optional 16-hex-char full CIU address override
  int8_t fix_channel_{-1};  // active-mode pinned channel (0..3); -1 = RSSI auto-scan
  RfAddress address_{};
  uint8_t aes_key_[AES_KEY_SIZE]{};

  /* Hardcoded protocol constants - same for all Nartis devices */
  static constexpr const char *PASSWORD_ = "123456";  // local pairing PIN, not sent over RF
  static constexpr uint16_t CLIENT_ADDRESS_ = 16;
  static constexpr uint16_t SERVER_ADDRESS_ = 1;
  static constexpr uint32_t RX_TIMEOUT_MS_DEFAULT_ = 3000;
  // Poll beacons per GET request before the request itself is re-sent.
  static constexpr uint8_t READ_MAX_POLLS_ = 3;
  // Steady-state GET reply wait. When the meter is listening it answers a
  // get-request in ~190 ms; a long wait only burns time when our request lands
  // in the meter's post-TX deaf window (it ignores frames that arrive too soon
  // after it just transmitted). So in the GET reply states we time out fast and
  // re-send, re-probing until the meter reopens its receiver - instead of
  // sitting through one 3 s stall. The short timeout applies only until the
  // first byte arrives; once a reply starts, RX_TIMEOUT_MS_ governs completion
  // so a large frame is never aborted mid-flight. (Pairing keeps the long
  // timeout + PAIR_RETRY_DELAY_MS_ pacing - it's one-time and works.)
  static constexpr uint32_t RX_REPLY_TIMEOUT_MS_DEFAULT_ = 900;
  // Failed attempts per logical GET, shared across every failure path (no
  // reply, unexpected reply, no data after the poll beacons, stale or
  // malformed data). An intermediate 0x5B does not reset it. Each re-send is
  // paced by GET_RETRY_DELAY_MS_.
  static constexpr uint8_t GET_REPLY_MAX_RETRIES_ = 6;
  static constexpr uint32_t GET_RETRY_DELAY_MS_ = 1000;
  // Mid-read SESSION_SETUP (0x53) handshakes allowed per cycle.
  static constexpr uint8_t MAX_REKEYS_PER_CYCLE_ = 2;
  // Pairing-step pacing - matches the real CIU's observed timings:
  //   * Retry after no response (probe->probe = 5755 ms, ACK->ACK = 5104 ms):
  //     combine TX (~200 ms) + RX_TIMEOUT_MS_ (3000 ms) + gate = ~5500 ms total.
  //   * First TX after RX 0x06: real CIU fires at +637 ms - fast.
  //   * First TX after RX 0x53 (mode-6 confirm): real CIU waits 5629 ms.
  //     Meter is doing key-install internally; faster than this gets dropped.
  static constexpr uint32_t PAIR_RETRY_DELAY_MS_         = 2300;  // gate during retry-after-timeout -> ~5.5 s total
  static constexpr uint32_t PAIR_POST_PROBE_DELAY_MS_    = 500;   // small settle after RX 0x06, before ACK TX
  static constexpr uint32_t PAIR_POST_SESSION_DELAY_MS_  = 5500;  // long gate after RX 0x53, before mode-6 TX
  // GET-cycle pacing - measured from a real-CIU normal session:
  //
  //   RX 0x5B keepalive  ->  TX data-request BEACON   ~ 4800 ms
  //   RX 0x43 response   ->  TX closing BEACON        ~ 4200 ms
  //
  // The 4-5 second window after RX 0x5B is the meter querying its OBIS
  // registers internally. Sending the BEACON earlier than that makes the
  // meter respond with 0x40 (cycle-close ack, no data) instead of 0x43
  // (data response). Use ~5000 ms to comfortably cover the meter's gap.
  static constexpr uint32_t READ_POLL_BEACON_DELAY_MS_     = 5000;
  static constexpr uint32_t READ_CLOSE_BEACON_DELAY_MS_     = 4500;

  // FAST PRIMING (experiment). The priming read is a throwaway engagement GET -
  // its 0x43 data is discarded, so it does NOT need the ~5 s pacing that exists
  // to let the meter prepare *real* data. We only need enough req-beacon polls
  // to engage the meter so the first real batch is answered directly. Using a
  // short delay + few retries cuts priming from ~15 s (3x5 s) to a few seconds.
  // These apply ONLY while !session_primed_; real batches keep the full pacing.
  // Tune up if the first real batch starts coming back sacrificial (0x40 no-data).
  static constexpr uint32_t PRIMING_POLL_BEACON_DELAY_MS_ = 1000;
  static constexpr uint8_t  PRIMING_MAX_POLL_RETRIES_     = 2;

  State state_{State::NOT_INITIALIZED};
  uint32_t state_entered_ms_{0};
  uint32_t session_start_ms_{0};  // millis() at update()/start_cycle_(); used to report session length at PUBLISH
  uint8_t retry_count_{0};       // poll beacons sent for the current GET request
  uint8_t get_retry_count_{0};   // failed attempts of the current logical GET
  bool get_retry_wait_{false};   // pace the next GET re-send by GET_RETRY_DELAY_MS_
  bool wake_retry_wait_{false};  // a re-delivered 0x43 answered the wake: pause before re-beacon
  uint8_t rekey_count_{0};       // mid-read 0x53 handshakes this cycle
  bool invoke_id_check_{true};   // YAML invoke_id_check
  // Runtime-configurable (YAML); seeded from the *_DEFAULT_ constants above.
  uint8_t user_batch_size_{USER_BATCH_SIZE_DEFAULT_};
  uint32_t rx_timeout_ms_{RX_TIMEOUT_MS_DEFAULT_};
  uint32_t rx_reply_timeout_ms_{RX_REPLY_TIMEOUT_MS_DEFAULT_};
  bool skip_fin_beacons_{false};   // YAML skip_fin_beacons - no closing beacon between batches
  uint8_t current_sensor_idx_{0};
  // The protocol maintains TWO independent TX sequence counters:
  //
  //   data_seq_   - used by mode-1 (DATA/probe, 0x46) and mode-2 (ACK, 0x44).
  //                 The real CIU starts at 2 -> 02, 03, 04, 05 ...
  //
  //   beacon_seq_ - used by mode-3 (BEACON, 0x08) and mode-6 (PLAIN_DATA, 0x00).
  //                 The real CIU sends mode-6 with seq=01. Independent from
  //                 data_seq_. Starts at 1.
  //
  // Conflating these into a single counter caused the meter to reject our MODE-6
  // (we sent seq=06 where the meter expects seq=01) and stay in a SESSION_SETUP
  // retransmit loop (the same SESSION_SETUP frame sent 3 times by the meter,
  // because our MODE-6 and BEACON were both seq-wrong).
  uint8_t data_seq_{2};
  uint8_t beacon_seq_{1};
  int8_t rssi_readings_[4]{};
  uint8_t rssi_scan_ch_{0};

  bool paired_{false};       // set once the handshake completes this boot
  bool session_primed_{false};  // priming GET done for THIS read cycle (reset every cycle)
  uint8_t pair_retry_{0};
  static constexpr uint8_t MAX_PAIR_RETRIES_ = 5;
  // Consecutive failed read cycles while paired_. When this hits
  // MAX_READ_FAILURES_BEFORE_REPAIR_ we drop the pairing and re-pair from
  // scratch on the next update() (the meter may have dropped our session).
  // Reset to 0 by a cycle that reaches PUBLISH.
  uint8_t consecutive_read_failures_{0};
  static constexpr uint8_t MAX_READ_FAILURES_BEFORE_REPAIR_ = 10;
  // Set by request_repair() (e.g. a HA button); consumed only when IDLE in
  // loop() so a press never interrupts an in-flight cycle.
  bool repair_requested_{false};
  // Set by request_read_now() (e.g. a HA button); consumed only when IDLE in
  // loop() so a press never interrupts an in-flight cycle. Unlike
  // repair_requested_ it does not drop the pairing session.
  bool read_now_requested_{false};

  esphome::ESPPreferenceObject pref_;
  // Bump when NvsPairingState layout/semantics change - a mismatch makes
  // load_pairing_state_() ignore the stored blob and re-pair.
  static constexpr uint32_t NVS_STATE_VERSION_ = 2;
  // On restore, advance the TX frame counter past any values that may have been
  // used in an in-flight cycle but not persisted before a crash, so the meter
  // never sees a replayed counter. Must exceed the encrypted-TX count of a
  // single cycle (counters are saved at end-of-cycle and on abort).
  static constexpr uint32_t FRAME_COUNTER_MARGIN_ = 256;

  bool use_alternative_channels_{false};  // selects the TX carrier rule; gates channel hopping
  uint8_t active_channel_{2};   // advertised+RX channel index; default ch2 = 434.26 MHz reply
  bool channel_locked_{false};  // true once the meter has replied on active_channel_
  uint8_t channel_hop_count_{0};
  // Probe-attempt budget when hopping: enough for a full sweep of the 4 custom
  // channels plus margin for meter wake-up (~2 passes of the 2 likeliest).
  static constexpr uint8_t MAX_CHANNEL_HOPS_ = 6;

  /* GET-batching state.
   * After pairing the meter requires one priming get-request-normal (single
   * OBIS) before it engages the with-list flow; after that we read the user-
   * configured sensors in get-request-with-list batches (up to 10 per frame).
   */
  uint8_t batch_start_idx_{0};                 // index into sensors_ of current batch's first attr
  uint8_t batch_count_{0};                     // attrs in the currently-pending batch
  /* DLMS invoke-id per logical GET (priming and each batch). Advances once per
   * new GET, wraps at 16 and carries on across cycles; every re-send of the
   * same GET keeps its id and attribute list. */
  uint8_t next_get_invoke_id_{1};
  uint8_t get_invoke_id_{0};
  bool get_pending_{false};  // a logical GET is in flight (its id is assigned)
  static constexpr uint8_t USER_BATCH_SIZE_DEFAULT_ = 5;

  /* Noisy-RX retry-within-window state.
   * On a parse failure where the frame's type byte isn't what we expect
   * (real meter responses are 0x06/0x40/0x43/0x53/0x5B; anything else is
   * noise), the WAIT_RESPONSE handlers re-arm the radio and listen for
   * another frame, up to MAX_RX_PARSE_RETRIES_ times, while still within
   * the RX_TIMEOUT_MS_ window of the current state.
   */
  uint8_t rx_parse_retries_{0};
  static constexpr uint8_t MAX_RX_PARSE_RETRIES_ = 3;

  /// Frames from another CIU (the meter's own display, or a second reader)
  /// heard this cycle. poll_rx_() drops them and keeps listening without
  /// touching rx_parse_retries_; the first one per cycle is logged as a warning.
  uint16_t foreign_ciu_frames_{0};

  std::array<uint8_t, MAX_RF_FRAME_SIZE> tx_buf_{};
  std::array<uint8_t, MAX_RF_FRAME_SIZE> rx_buf_{};

  uint8_t rx_accum_buf_[MAX_RF_FRAME_SIZE]{};
  uint8_t rx_payload_buf_[MAX_DLMS_APDU_SIZE]{};
  uint8_t rx_dlms_buf_[MAX_DLMS_APDU_SIZE]{};
  DlmsValue rx_values_[DlmsClient::MAX_LIST_ATTRS]{};
  uint16_t rx_class_ids_[DlmsClient::MAX_LIST_ATTRS]{};
  size_t rx_accum_len_{0};
  size_t rx_expected_len_{0};
  bool rx_active_{false};
  uint32_t rx_tail_wait_ms_{0};  // 0 = not waiting; else millis() when tail-wait started
  /// Attempts abandoned because the RADIO itself reported a fault (it was not in
  /// RX, or a future backend's FIFO overflowed / SPI went quiet). Kept apart
  /// from the no-reply and bad-frame paths on purpose: those two say something
  /// about the link or the meter, this one says something about the board, and
  /// conflating them is what sends a hardware fault to be debugged as poor
  /// reception.
  uint32_t radio_error_count_{0};
  uint32_t rx_drain_stall_ms_{0};  // millis() of last chunk-drain progress; 0 = none yet
  // Tail-byte wait: at 2400 bps each byte takes ~3.3 ms, so the longest possible
  // tail - (radio_->rx_chunk_size() - 1) = 14 bytes on the CMT2300A - takes
  // ~47 ms to arrive. Must wait long enough that all of them are in the FIFO
  // before we read by length.
  // Observed in practice: the on-air CRC `44 A8` read back as `00 00` with the
  // old 30 ms wait - i.e. we read the FIFO before the last 2 bytes had arrived.
  // 70 ms covers the 14-byte worst case with margin.
  static constexpr uint32_t RX_TAIL_WAIT_MS_ = 70;
  // Drain-stall recovery: once the packet is fully received the chip stops
  // asserting its threshold signal even with a full chunk still unread in the
  // FIFO - the chunk-drain then halts at a multiple of the chunk size
  // (observed 45/66, 75/93). If the drain has found nothing for this long while
  // bytes are still owed, reception is over and the remainder is sitting in the
  // 64 B FIFO; read it directly by length. Must exceed the in-flight inter-chunk
  // gap (~60 ms at this bitrate) so it never misfires mid-stream.
  static constexpr uint32_t RX_DRAIN_STALL_MS_ = 100;

  std::vector<SensorEntry> sensors_;
};

/// Momentary button entity that asks the hub to re-pair. Defers to the hub's
/// request_repair(), which drops the session and re-pairs once idle.
class NartisRepairButton : public esphome::button::Button {
 public:
  void set_parent(NartisRfMeterComponent *parent) { parent_ = parent; }

 protected:
  void press_action() override {
    if (parent_ != nullptr)
      parent_->request_repair();
  }
  NartisRfMeterComponent *parent_{nullptr};
};

/// Momentary button entity that asks the hub to start one read cycle now -
/// what the periodic update() does, on demand. Defers to the hub's
/// request_read_now(), which starts a fresh cycle once idle and keeps the
/// pairing session intact.
class NartisReadNowButton : public esphome::button::Button {
 public:
  void set_parent(NartisRfMeterComponent *parent) { parent_ = parent; }

 protected:
  void press_action() override {
    if (parent_ != nullptr)
      parent_->request_read_now();
  }
  NartisRfMeterComponent *parent_{nullptr};
};

}  // namespace esphome::nartis_rf_meter
