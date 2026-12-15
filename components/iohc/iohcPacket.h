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

#ifndef IOHC_PACKET_H
#define IOHC_PACKET_H

#include <vector>
#include <string>

#include "iohc_board_config.h"

#if defined(RADIO_SX127X)
#include "SX1276Helpers.h"
#endif

#define RESET_AFTER_LAST_MSG_US         15000
#define MAX_FRAME_LEN                   32
#define IOHC_INBOUND_MAX_PACKETS        255     // Maximum Inbound packets buffer
#define IOHC_OUTBOUND_MAX_PACKETS       20      // Maximum Outbound packets

namespace IOHC {
    typedef uint8_t address[3];

    struct CB1 {
        uint8_t MsgLen: 5; //1
        uint8_t Protocol: 1; //2
        uint8_t StartFrame: 1; //3
        uint8_t EndFrame: 1; //4
    };

    struct CB2 {
        uint8_t Version: 2;
        uint8_t Prio: 1;
        uint8_t Unk2: 1;
        uint8_t Unk3: 1;
        uint8_t LPM: 1;
        uint8_t Routed: 1;
        uint8_t Beacon: 1;
    };

    union CtrlByte1Union {
        uint8_t asByte;
        CB1 asStruct;
    };

    union CtrlByte2Union {
        uint8_t asByte;
        CB2 asStruct;
    };

    /// Common frame header
    struct _header {
        CtrlByte1Union CtrlByte1; //1
        CtrlByte2Union CtrlByte2; //1
        address target; //3
        address source; //3
        uint8_t cmd; //1
    };

    struct Acei {
        uint8_t isvalid: 1;
        uint8_t extended: 2;
        uint8_t service: 2;
        uint8_t level: 3;
    };

    union AceiUnion {
        uint8_t asByte;
        Acei asStruct;
    };

    //61 0110 0001
    //83 1000 0011
    inline void setAcei(AceiUnion&acei, uint8_t value) {
        acei.asByte = value;
        // acei.level = (value >> 5) & 0x07;
        // acei.service = (value >> 3) & 0x03;
        // acei.extended = (value >> 1) & 0x03;
        // acei.isvalid = value & 0x01;
    }

    struct _p0x00_16 {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main[2];
        uint8_t fp1;
        uint8_t fp2;
        uint8_t data[2];
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    // 2W CMD 0x00 (Activate/Execute), controller -> motor. No HMAC: 2W
    // authenticates with the 0x3C/0x3D challenge/response instead of 1W's
    // self-signed frames. 6 bytes: org=0x01 (User), acei=0xE7, main = 0x0000
    // (Open) / 0xC800 (Close) / 0xD200 (Stop) / (100-p)*2 for a position (the
    // same formula as 1W), then 2 bytes that are always 0x00 (purpose
    // unknown, sent as-is).
    struct _p0x00_2w {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main[2];
        uint8_t reserved[2];
    };

    struct _p0x00_14 {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main[2];
        uint8_t fp1;
        uint8_t fp2;
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    struct _p0x01_13 {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main; //[2];
        uint8_t fp1;
        uint8_t fp2;
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    struct _p0x20_15 {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main[2];
        uint8_t fp1;
        uint8_t fp2;
        uint8_t fp3;
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    struct _p0x20_13 {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main[2];
        uint8_t fp1;
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    struct _p0x20_16 {
        uint8_t origin;
        AceiUnion acei;
        uint8_t main[2];
        uint8_t fp1;
        uint8_t fp2;
        uint8_t data[2];
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    struct _p0x2b {
        uint8_t actuator[2];
        address backbone;
        uint8_t manufacturer;
        uint8_t info;
        uint8_t tstamp[2];
    };
/// 1) 1W PAIR
    struct _p0x2e {
        uint8_t data;
        uint8_t sequence[2];
        uint8_t hmac[6];
    };
/// 3) 1W ADD**
    struct _p0x30 {
        uint8_t enc_key[16];
        uint8_t man_id;
        uint8_t data;
        uint8_t sequence[2];
    };

    // 0x1E: Identify. In 2W it is a bare 2-byte payload without HMAC (the
    // challenge/response authenticates it). No 1W reference documents it (no
    // physical remote has an Identify button); this 1W form is self-signed
    // like _p0x2e (Pair/Remove), since 1W has no challenge round trip.
    struct _p0x1e {
        uint8_t data[2];
        uint8_t sequence[2];
        uint8_t hmac[6];
    };

    // --- 2W pairing structs ---
    // The pairing sequence, controller-initiated, as in
    // laberning/home_io_control:
    //   Controller -> 0x28 DISCOVER (broadcast, 0-byte)
    //   Device     -> 0x29 DISCOVER_RESP (device metadata, see _p0x29_resp)
    //   Controller -> 0x31 KEY_INIT (0-byte)
    //   Device     -> 0x3C CHALLENGE_REQ (6-byte, see _p0x3c below)
    //   Controller -> 0x32 KEY_TRANSFER (16-byte, see _p0x32 below)
    //   Device     -> 0x33 KEY_CONFIRM (0-byte)
    //   Controller -> 0x6F SET_CONFIG1 (best-effort, see _p0x6f below)
    // 0x28, 0x31, 0x33: 0-byte payloads, no struct needed; the
    // `dataLen != 0` guard in decode() skips field access for them and the
    // `[cmd2w_name]` label identifies them in the log.

    // 0x29 DISCOVER_RESP: the device's reply to a 0x28, up to 9 bytes of
    // metadata. Discover & Pair takes the device address from the frame
    // header and the power class from the flags byte; the other fields are
    // for the log only.
    struct _p0x29_resp {
        uint8_t type_subtype[2];  // packed device type/subtype
        address backbone;         // backbone address
        uint8_t manufacturer;     // 1=Velux 2=Somfy 3=Honeywell ... 11=Overkiz, see proto_constants.h manufacturer table
        uint8_t flags;            // "Multi Information Byte": turnaround class, power-save mode, etc.
        uint8_t timestamp[2];
    };

    // 0x6F SET_CONFIG1: best-effort, sent once after pairing to ask the
    // device to send status updates. Fixed payload, as in
    // laberning/home_io_control.
    struct _p0x6f {
        uint8_t data[5];  // {0xE0, 0x10, 0x0A, 0x08, 0x00}
    };

    // 0x32 KEY_TRANSFERT: controller -> motor, 16-byte AES-ECB(transfert_key, IV)
    // XOR transfert_key, per upstream's RECEIVED_LAUNCH_KEY_TRANSFERT_0x38
    // handler.
    struct _p0x32 {
        uint8_t encrypted_key[16];
    };

    // 0x3C CHALLENGE_REQUEST / 0x3D CHALLENGE_ANSWER: a 6-byte challenge or
    // answer. Upstream's 0x3D can also be 16 bytes during key transfer, so
    // dataLen is authoritative over this struct's fixed size.
    struct _p0x3c {
        uint8_t challenge[6];
    };
    struct _p0x3d {
        uint8_t response[6];
    };

    // 0x03: controller -> motor status query, 3-byte payload
    // {0x03, 0x00, 0x00} (iown-homecontrol's docs/commands.md).
    struct _p0x03 {
        uint8_t data[3];
    };

    // 0x04 Private Command Answer (the motor's status). After the target
    // and current positions and the remaining travel time comes a 3-byte
    // address: the controller that last commanded a move, which is not
    // necessarily the controller asking (a 1W remote identity shows up
    // there after a 1W move).
    // Byte layout of a status-poll answer per laberning/home_io_control
    // (hub_status.cpp PRIVATE_RESPONSE_*): status (execution state in bits
    // 2:0), then the TARGET position at 2-3 and the CURRENT position at 4-5
    // (raw/512 = closure %), the remaining travel seconds at 6-7.
    struct _p0x04_14 {
        uint8_t status;
        uint8_t unknown1;
        uint8_t target[2];
        uint8_t current[2];
        uint8_t remaining[2];
        address commanding_controller; // last controller to command a move, not necessarily the one asking
        uint8_t unmapped2[3];
    };

    // --- Seen in captures of a hub removing and re-adding a device ---

    // 0x2A DISCOVER_REMOTE: a hub broadcasts this (to a broadcast-style
    // target, e.g. "003B") searching for a remote-type device. 12-byte
    // payload, meaning of the bytes unknown; only seen unanswered (no 0x2B
    // DISCOVER_REMOTE_ANSWER), so the answer's shape is unknown.
    struct _p0x2a {
        uint8_t data[12];
    };

    // 0x2E / 0x2F in a **2W context**: distinct from 1W's own 0x2E
    // (Pair/learning marker, see _p0x2e above) - this is a crypto-verified
    // device-confirmation ping a hub uses to roll-call its known devices.
    // The hub sends 0x2E DATA=0x02, the device answers 0x3C, the hub answers
    // 0x3D, the device confirms with 0x2F DATA=0x02. The payload was 0x02 on
    // every device seen; whether it is a fixed marker or a type code is
    // unknown.
    struct _p0x2e_2w {
        uint8_t data;
    };
    struct _p0x2f {
        uint8_t data;
    };

    // 0x19: not in iohcDevice.h's commandId enum. 1-byte payload (0x03
    // seen), wrapped in the 0x3C/0x3D challenge/response and answered with
    // 0xFE STATUS (0x05 = success). Seen only right after a hub added a
    // device (after its first 0x2E/0x2F roll-call), so probably part of
    // registering it. Name unknown, hence PRIVATE_UNKNOWN_0x19.
    struct _p0x19 {
        uint8_t data;
    };

    // 0x51 GET_NAME answer (2W context): 16-byte plain ASCII device name
    // (longer names are cut at 16 bytes). Matches the command byte used by the
    // existing 1W GET_NAME implementation in iohc_remote1w.cpp, but the 2W
    // version requires the 0x3C/0x3D challenge/response round trip first
    // (the existing 1W GET_NAME is unauthenticated).
    struct _p0x51 {
        char name[16];
    };

    // 0x52 SET_NAME (2W context): box -> device, 16-byte plain ASCII name
    // (same shape/byte layout as the 0x51 answer above, kept as its own
    // struct per this file's one-struct-per-command-byte convention).
    // A hub sends it right after a first-time pairing, without a
    // challenge/response around it, so it is best-effort like 0x6F
    // SET_CONFIG1.
    struct _p0x52 {
        char name[16];
    };

    union _msg {
        _p0x01_13 p0x01_13;
        _p0x00_14 p0x00_14;
        _p0x20_15 p0x20_15;
        _p0x20_13 p0x20_13;
        _p0x00_16 p0x00_16;
        _p0x20_16 p0x20_16;
        _p0x2b p0x29;
        _p0x2b p0x2b;
        _p0x2e p0x2e;
        _p0x30 p0x30;
        _p0x2e p0x39; // same format of 2e
        _p0x1e p0x1e;
        _p0x29_resp p0x29_resp;
        _p0x6f p0x6f;
        _p0x32 p0x32;
        _p0x3c p0x3c;
        _p0x3d p0x3d;
        _p0x03 p0x03;
        _p0x04_14 p0x04_14;
        _p0x2a p0x2a;
        _p0x2e_2w p0x2e_2w;
        _p0x2f p0x2f;
        _p0x19 p0x19;
        _p0x51 p0x51;
        _p0x52 p0x52;
        _p0x00_2w p0x00_2w;
    };

    struct _packet {
        _header header;
        _msg msg;
    };

    typedef union {
        uint8_t buffer[MAX_FRAME_LEN];
        _packet packet;
    } Payload;

    /* keep the size of variable lenght of data */
    typedef struct {
        uint8_t memorizedCmd;
        std::vector<uint8_t> memorizedData;
    } Memorize;

    inline unsigned long packetStamp = 0L;
    inline unsigned long relStamp = 0L;
    inline size_t lastSendCmd = 0xFF;
    inline address lastFromAddress = {0};
    /**
    Class implementing the IOHC packet received/sent, including some additional members useful to track/control Radio parameters and timings
    */
    class iohcPacket {
    public:
        iohcPacket() = default;

        ~iohcPacket() = default;

        Payload payload{};
        uint8_t buffer_length = 0;
        uint32_t frequency = CHANNEL2; // Both 1W & 2W
        unsigned long repeatTime = 0L;
        uint8_t repeat = 0;
        bool lock = false;
        // Preamble length (SX1276 bytes) of the FIRST transmission of this packet.
        // 0 keeps the default long wake-up preamble every send starts with. Set it
        // for frames that must reach an always-listening receiver behind a short
        // start preamble (the 2W discovery broadcast): real controllers send the
        // discovery behind about 52 bytes, and some receivers ignore a long one.
        uint16_t start_preamble = 0;
        // Skips the radio's inter-send gap. Set on 2W pairing frames and on
        // answers to a frame addressed to this bridge: a device only listens
        // for its answer for a few milliseconds, and these are single frames
        // that cannot form the multi-motor burst the gap guards against.
        bool skip_send_gap = false;
        unsigned long delayed = 0;

        double afc{}; // AFC freq correction applied
        uint8_t snr{}; // in dB
        float rssi{}; // dBm, taken when the frame started; NAN when that was not seen
        uint8_t lna{}; // LNA attenuation in dB

        void decode(bool verbosity = false);
        std::string decodeToString(bool verbosity = false);

    protected:
        uint8_t source_originator[3] = {0};
    };
}
#endif
