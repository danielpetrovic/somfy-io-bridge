/*
   Copyright (c) 2024. CRIDP https://github.com/cridp

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

           http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
 */

#ifndef IOHC_RADIO_H
#define IOHC_RADIO_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Delegate.h"
#include <cstdint>
#include <queue>

#include "iohc_board_config.h"
#include "iohcCryptoHelpers.h"
#include "iohcPacket.h"

#if defined(RADIO_SX127X)
        #include "SX1276Helpers.h"
#endif
#if defined(RADIO_SX126X)
        #include "SX126xHelpers.h"
#endif
#if defined(ESP32)
    #include "TickerUsESP32.h"
#endif

#define SM_GRANULARITY_US               130ULL  // Ticker function frequency in uS (100 minimum) 4 x 26µs = 104
#define SM_GRANULARITY_MS               1       // Ticker function frequency in uS
#define SM_PREAMBLE_RECOVERY_TIMEOUT_US 1378 // 12500   // SM_GRANULARITY_US * PREAMBLE_LSB //12500   // Maximum duration in uS of Preamble before reset of receiver
#define DEFAULT_SCAN_INTERVAL_US        13520   // Default uS between frequency changes

/*
    Singleton class to implement an IOHC Radio abstraction layer for controllers.
    Implements all needed functionalities to receive and send packets from/to the air, masking complexities related to frequency hopping
    IOHC timings, async sending and receiving through callbacks, ...
*/
namespace IOHC {
    using IohcPacketDelegate = Delegate<bool(iohcPacket *iohc)>;

    class iohcRadio  {
        public:
            static iohcRadio *getInstance();
            virtual ~iohcRadio() = default;
            enum class RadioState : uint8_t {
                IDLE,        ///< Default state: nothing happening
                RX,          ///< Receiving mode
                TX,          ///< Transmitting mode
                SYNC,        ///< Sync word received (DIO2), frame arriving
                PAYLOAD,     ///< Payload available
                LOCKED,      ///< Frequency locked
                ERROR        ///< Error or unknown state
            };
            void start(uint8_t num_freqs, uint32_t *scan_freqs, uint32_t scanTimeUs, IohcPacketDelegate rxCallback, IohcPacketDelegate txCallback);
            // Retune the carrier to a specific frequency, bypassing the
            // num_freqs/currentFreqIdx auto-hop machinery (that stays
            // disabled, num_freqs stays 1; the channel hop is
            // IOHCComponent::maybe_hop_(), and every send retunes first). In
            // RX it restarts the receiver on the new channel. Also updates
            // scan_freqs[currentFreqIdx] so received packets keep getting
            // tagged with the frequency they actually arrived on
            // (iohcRadio::receive() reads that array to set
            // iohcPacket::frequency).
            void retune(uint32_t freq_hz);
            // The frequency the radio is tuned to (the last retune()).
            uint32_t tuned_freq() const {
                return (scan_freqs != nullptr && currentFreqIdx < num_freqs) ? scan_freqs[currentFreqIdx] : 0;
            }
            // Restarts the receiver on its channel: standby -> RX once, which
            // clears a latched PreambleDetect or SyncAddressMatch flag and ends
            // a SYNC state whose frame never completed (the DIO2 interrupt is
            // rising-edge only, so nothing else ends it). No-op while
            // transmitting.
            void recover_rx();
            void send(iohcPacket *packet);
            void send(std::vector<iohcPacket*>&iohcTx);
            static void setRadioState(RadioState newState);
            static const char* radioStateToString(RadioState state);
            volatile static RadioState radioState;
            static void tickerCounter(iohcRadio *radio);
            static volatile bool txComplete;
            // Reception counters, counted in the interrupt since boot: sync
            // words received, and complete frames (the chip signals one only
            // when its CRC is right; a frame with a bad CRC leaves only its
            // sync word).
            static volatile uint32_t syncs_detected;
            static volatile uint32_t frames_completed;
            //static void setPreambleLength(uint16_t preambleLen);

            // Minimum gap enforced between the start of one queued send batch
            // and the next, regardless of how many covers/automations queue
            // commands at once - see startQueuedSend()'s own comment for why.
            // Called from IOHCComponent::loop() so a batch that arrives while
            // still cooling down gets retried automatically once it elapses,
            // rather than only being drained by the next unrelated send().
            void startQueuedSend();

            // Nothing transmitting and nothing waiting to: a retune now cannot
            // land in the middle of a transmission.
            bool tx_idle() const {
                return radioState != RadioState::TX && packets2send.empty() && sendQueue.empty();
            }

        private:
            iohcRadio();
            bool receive(bool stats);
            bool sent(iohcPacket *packet);
            void queueSend(std::vector<iohcPacket*> &iohcTx);

            static uint32_t last_send_started_us_;
            // Minimum gap between two sends, whatever the automation layer
            // does: when many covers are commanded at once, the queue never
            // sends their frames back to back with no gap between motors.
            static constexpr uint32_t MIN_INTER_SEND_US = 500000;  // 500ms

            // GitHub issue #5: onTxTicker() only ever returned to RX via
            // the TXDONE success path - if the DIO0 ISR missed the edge and
            // the REG_IRQFLAGS2 poll fallback also missed it, the ticker
            // just kept re-firing and returning early forever, leaving the
            // PA keyed as TRANSMITTER indefinitely
            // (jamming reception for every io device in range, including
            // the physical Situo remotes, with no self-healing since WiFi/
            // API/logging all keep running normally). This is a wall-clock
            // deadline (not a tick count, since repeatTime varies per
            // packet) on how long a single on-air attempt is allowed to
            // wait for TXDONE before onTxTicker() gives up and forces the
            // radio back to RX itself. Real frame airtime here is well
            // under 100ms, so this is a generous margin with no realistic
            // false-positive risk.
            static constexpr uint32_t TX_TIMEOUT_US = 1000000;  // 1s
            uint32_t tx_attempt_started_us_ = 0;

            static iohcRadio *_iohcRadio;
            static uint8_t _flags[2];
            volatile static unsigned long _g_payload_millis;

            volatile static bool send_lock;

            volatile uint32_t tickCounter = 0;
            volatile uint32_t preCounter = 0;
            volatile uint8_t txCounter = 0;
            static void IRAM_ATTR onTxTicker(void *arg);

            uint8_t num_freqs = 0;
            uint32_t *scan_freqs{};
            uint32_t scanTimeUs{};
            uint8_t currentFreqIdx = 0;
            // RegRssiValue is live: once a frame has been received it reads the
            // noise floor again. So the level is taken when the frame's sync
            // word arrives (the receiver in SYNC, see tickerCounter()), as in
            // laberning/home_io_control's RadioSX1276 (latch_rssi_at_sync_()),
            // and kept for that frame; a frame whose sync word was not seen
            // gets no level (NAN).
            volatile bool rssi_latched_ = false;
            volatile uint8_t rssi_raw_ = 0;

        #if defined(ESP8266)
            Timers::TickerUs Sender;
        #elif defined(ESP32)
            TimersUS::TickerUsESP32 Sender;
        #endif
            iohcPacket *iohc{};
            
            IohcPacketDelegate rxCB = nullptr;
            IohcPacketDelegate txCB = nullptr;
            std::vector<iohcPacket*> packets2send{};
            std::queue<std::vector<iohcPacket*>> sendQueue{};
        protected:
            static void i_sync();
            static void i_payload();

        #if defined(CC1101)
            uint8_t lenghtFrame=0;
        #endif
    };
}
#endif
