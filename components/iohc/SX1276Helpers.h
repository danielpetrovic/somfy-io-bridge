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

#ifndef SX1276HELPERS_H
#define SX1276HELPERS_H

#include "sx1276Regs-Fsk.h"

#if defined(ESP8266)

#elif defined(ESP32)
    #include "mbedtls/aes.h"        // AES functions
#endif

#define LSBFIRST 0
#define MSBFIRST 1

#define KHz     *1000
#define MHz     (KHz *1000)
#define FXOSC   32000000
#define LOWER   525000000
#define HIGHER  779000000

#define SPI_Write   0x80
#define SPI_Read    0x00

// GitHub issue #5: these were unconditional while(!flag); spins - if the
// underlying SPI/PLL never raises the ready flag (chip fault, bad SPI
// transaction), setTx()/setRx() never returns and the CPU hangs with the PA
// already keyed as TRANSMITTER (REG_OPMODE is written *before* this wait).
// That's the same "keyed forever" hazard as onTxTicker()'s own missing
// TXDONE deadline, just one layer lower - a wall-clock timeout in the
// ticker alone can't reach a CPU stuck inside setTx() itself. Real
// TXREADY/PLL lock happens in well under 1ms, so this bound is generous.
#define READY_MAX_POLLS 100000u
#define TxReady  { \
    uint32_t _tx_ready_polls = 0; \
    while (!(readByte(REG_IRQFLAGS1) & RF_IRQFLAGS1_TXREADY)) { \
        if (++_tx_ready_polls > READY_MAX_POLLS) { \
            ESP_LOGE(TAG, "TxReady: TXREADY flag never set after %u polls - proceeding anyway", READY_MAX_POLLS); \
            break; \
        } \
    } \
}   // Check for TxReady flag, bounded
#define RxReady  { \
    uint32_t _rx_ready_polls = 0; \
    while (!(readByte(REG_IRQFLAGS1) & RF_IRQFLAGS1_PLLLOCK)) { \
        if (++_rx_ready_polls > READY_MAX_POLLS) { \
            ESP_LOGE(TAG, "RxReady: PLLLOCK flag never set after %u polls - proceeding anyway", READY_MAX_POLLS); \
            break; \
        } \
    } \
}   // Check for PllLock flag; do not use with sequencer, bounded

#define RF_PACKETCONFIG2_IOHOME_POWERFRAME  0x10    // Missing from SX1276 FSK modem registers and bits definitions

/*
    Helper functions to setup and manage SX1276 registry configuration, query status and SPI interaction
*/
namespace Radio {
    enum class Carrier {
        Frequency,
        Deviation,
        Bandwidth,
        Bitrate,
        Modulation
    };

    enum Modulation:uint32_t {
        OOK = 0x00,
        FSK,
        LoRa
    };

    struct WorkingParams {
        uint32_t    carrierFrequency;
        uint8_t     rfOpMode;
        uint32_t    bitRate;
        uint32_t    deviation;
        uint8_t     seqConf[2];
    };

    struct regBandWidth {
        uint8_t     Mant;
        uint8_t     Exp;
    };

    void initHardware();
    void initRegisters(uint8_t maxPayloadLength);
    void calibrate();
    void setStandby();
    void setTx();
    void setRx();
    // RegRxConfig as set in initRegisters(): AFC and AGC auto, RX triggered
    // by PreambleDetect, restart on collision. retune() writes it again with
    // RestartRxWithPllLock to restart the receiver on the new channel.
    static constexpr uint8_t RX_CONFIG_VALUE = RF_RXCONFIG_AFCAUTO_ON | RF_RXCONFIG_AGCAUTO_ON |
                                               RF_RXCONFIG_RXTRIGER_PREAMBLEDETECT |
                                               RF_RXCONFIG_RESTARTRXONCOLLISION_ON;
    void setPreambleLength(uint16_t preambleLen);
    void clearBuffer();
    void clearFlags();
    // Transmit power on PA_BOOST, 2 to 20 dBm (clamped), default 17 dBm.
    // 2 to 17 dBm uses the normal PA; 18 to 20 dBm switches the +20 dBm PA DAC
    // mode on (meant for a low duty cycle). setTxPower() only stores the value;
    // applyTxPower() writes it, in standby before a transmission (and at init).
    void setTxPower(int8_t dbm);
    void applyTxPower(bool force = false);
    // Instantaneous RSSI in dBm (REG_RSSIVALUE, +-2dBm precision per the
    // RSSICONFIG smoothing already set in initRegisters()). Only meaningful
    // while the radio is in RX - used for Listen-Before-Talk (LBT) before a
    // 2W transmission, see IOHC::IOHCController2W's listen_before_talk().
    float readRssi();
    bool preambleDetected();
    bool syncedAddress();
    bool dataAvail();
    bool crcOk();
    uint8_t readByte(uint8_t regAddr);
    void readBytes(uint8_t regAddr, uint8_t *out, uint8_t len);
    bool writeByte(uint8_t regAddr, uint8_t data, bool check = NULL);
    bool writeBytes(uint8_t regAddr, uint8_t *in, uint8_t len, bool check = NULL);
    bool inStdbyOrSleep();
    bool setParams();
    bool setCarrier(Carrier param, uint32_t value);
    regBandWidth bwRegs(uint8_t bandwidth);
    void dump();
    void dumpReal();
    int dump_fsk_registers(const uint8_t *regs);

    uint16_t readWord(uint8_t regAddr);
    void writeWord(uint8_t regAddr, uint16_t value);
    
}
#endif // SX1276HELPERS_H
