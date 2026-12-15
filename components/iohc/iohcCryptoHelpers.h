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

// Port of upstream's iohcCryptoHelpers.h. The ESP32 path is pure mbedtls,
// no library beyond what arduino-esp32 bundles. Upstream's
// crypto2Wutils.h is not vendored: none of its symbols are used here, and
// the 2W functions below follow laberning/home_io_control instead.

#ifndef CRYPTO_H
#define CRYPTO_H

#include "iohc_board_config.h"
#include <string>
#include <vector>
#include <tuple>

#if defined(ESP8266)
    #include <Crypto.h>
    #include <AES.h>
    #include <CTR.h>
#elif defined(ESP32)
    #include "mbedtls/aes.h"        // AES functions
#endif

#define CRC_POLYNOMIAL_CCITT    0x8408

uint8_t hexStringToBytes(std::string hexString, uint8_t *byteString);
std::string bytesToHexString(const uint8_t *byteString, uint8_t len);

namespace iohcCrypto {
    uint16_t computeCrc(uint8_t data, uint16_t crc);
    uint16_t radioPacketComputeCrc(uint8_t *buffer, uint8_t bufferLength);
    uint16_t radioPacketComputeCrc(std::vector<uint8_t>& buffer);
    void encrypt_1W_key(const uint8_t *node_address, uint8_t *key);
    void create_1W_hmac(uint8_t *hmac, const uint8_t *seq_number, uint8_t *controller_key, const std::vector<uint8_t>& frame_data);

    // 2W pairing and control crypto, built on constructInitialValue()'s
    // `challenge` branch (the same primitive create_1W_hmac() uses for its
    // `sequence_number` branch). Matches laberning/home_io_control's
    // proto_crypto.cpp (construct_iv(), create_hmac(), crypt_key()), and its
    // TRANSFER_KEY is identical to this file's `transfer_key`. Every 2W
    // exchange is authenticated with the per-installation 16-byte system key
    // (generated once by the controller, never sent in the clear); the fixed,
    // public transfer_key only hides the system key in the one-time
    // KEY_TRANSFERT (0x32) frame.

    // Builds the 16-byte KEY_TRANSFERT (0x32) payload sent after a device's
    // CHALLENGE_REQUEST (0x3C) 6-byte challenge, during the key-exchange
    // phase of pairing (CMD_KEY_INIT 0x31 -> 0x3C -> this -> CMD_KEY_CONFIRM
    // 0x33). IV = constructInitialValue({0x31}, challenge), AES-ECB encrypted
    // under the fixed, public transfer_key, then XORed with `system_key`
    // (laberning/home_io_control's create_key_transfer()).
    void build_key_transfert_response(const uint8_t *motor_challenge, const uint8_t *system_key, uint8_t *out_response16);

    // Builds a 6-byte CHALLENGE_ANSWER (0x3D) payload in response to a
    // device's CHALLENGE_REQUEST (0x3C) 6-byte challenge, authenticating
    // whichever command was last sent (`last_sent_cmd` + `last_sent_data`).
    // IV = constructInitialValue({last_sent_cmd} + last_sent_data,
    // challenge), AES-ECB encrypted under `system_key` (the shared secret
    // set at pairing), first 6 bytes of the result. Matches
    // laberning/home_io_control's create_hmac()/create_challenge_resp().
    void build_challenge_answer(uint8_t last_sent_cmd, const std::vector<uint8_t>& last_sent_data, const uint8_t *challenge, const uint8_t *system_key, uint8_t *out_answer6);
}
#endif
