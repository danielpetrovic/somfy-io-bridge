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

#include "iohcCryptoHelpers.h"
#include "esphome/core/log.h"
#include <cstring>

static const char *const TAG = "iohc.crypto";
/*
    Helper function to convert a string containing hex numbers to a bytes sequence; one byte every two characters
*/
uint8_t hexStringToBytes(const std::string hexString, uint8_t *byteString) {
size_t i;

    if (hexString.length() % 2 != 0)
        return 0;

    for (i = 0; i < hexString.length(); i += 2)
        byteString[i/2] = (char) strtol(hexString.substr(i, 2).c_str(), nullptr, 16);

    return i/2;
}

/**
    Helper function to convert a byte sequence to an hex string
*/
std::string bytesToHexString(const uint8_t *byteString, uint8_t len) {
    char rec[len*2+1];

    for (uint8_t i=0; i<len; i++)
        sprintf((rec+(i*2)), "%2.2x", byteString[i]);

    return std::string(rec);
}

namespace iohcCrypto {
    std::string transfer_key = "34c3466ed88f4e8e16aa473949884373";


#if defined(ESP8266)
    AES128 aes128;
    CTR<AES128> ctraes128;
#endif

#if defined(ESP32)
/*
    Self-contained AES-128 block encryption (FIPS-197), copied from
    laberning/home_io_control's proto_crypto.cpp (MIT, see
    LICENSES/MIT-home_io_control.txt); only the encrypt direction, the only one
    io-homecontrol uses. It replaces mbedTLS, whose AES header is no longer
    public in ESP-IDF 6 (mbedTLS 4), the default framework since ESPHome 2026.12.
*/
namespace {
constexpr uint8_t AES_BLOCK_SIZE = 16;
constexpr uint8_t AES_KEY_SIZE = 16;

const uint8_t AES_SBOX[256] = {
    0x63, 0x7C, 0x77, 0x7B, 0xF2, 0x6B, 0x6F, 0xC5, 0x30, 0x01, 0x67, 0x2B, 0xFE, 0xD7, 0xAB, 0x76, 0xCA, 0x82, 0xC9,
    0x7D, 0xFA, 0x59, 0x47, 0xF0, 0xAD, 0xD4, 0xA2, 0xAF, 0x9C, 0xA4, 0x72, 0xC0, 0xB7, 0xFD, 0x93, 0x26, 0x36, 0x3F,
    0xF7, 0xCC, 0x34, 0xA5, 0xE5, 0xF1, 0x71, 0xD8, 0x31, 0x15, 0x04, 0xC7, 0x23, 0xC3, 0x18, 0x96, 0x05, 0x9A, 0x07,
    0x12, 0x80, 0xE2, 0xEB, 0x27, 0xB2, 0x75, 0x09, 0x83, 0x2C, 0x1A, 0x1B, 0x6E, 0x5A, 0xA0, 0x52, 0x3B, 0xD6, 0xB3,
    0x29, 0xE3, 0x2F, 0x84, 0x53, 0xD1, 0x00, 0xED, 0x20, 0xFC, 0xB1, 0x5B, 0x6A, 0xCB, 0xBE, 0x39, 0x4A, 0x4C, 0x58,
    0xCF, 0xD0, 0xEF, 0xAA, 0xFB, 0x43, 0x4D, 0x33, 0x85, 0x45, 0xF9, 0x02, 0x7F, 0x50, 0x3C, 0x9F, 0xA8, 0x51, 0xA3,
    0x40, 0x8F, 0x92, 0x9D, 0x38, 0xF5, 0xBC, 0xB6, 0xDA, 0x21, 0x10, 0xFF, 0xF3, 0xD2, 0xCD, 0x0C, 0x13, 0xEC, 0x5F,
    0x97, 0x44, 0x17, 0xC4, 0xA7, 0x7E, 0x3D, 0x64, 0x5D, 0x19, 0x73, 0x60, 0x81, 0x4F, 0xDC, 0x22, 0x2A, 0x90, 0x88,
    0x46, 0xEE, 0xB8, 0x14, 0xDE, 0x5E, 0x0B, 0xDB, 0xE0, 0x32, 0x3A, 0x0A, 0x49, 0x06, 0x24, 0x5C, 0xC2, 0xD3, 0xAC,
    0x62, 0x91, 0x95, 0xE4, 0x79, 0xE7, 0xC8, 0x37, 0x6D, 0x8D, 0xD5, 0x4E, 0xA9, 0x6C, 0x56, 0xF4, 0xEA, 0x65, 0x7A,
    0xAE, 0x08, 0xBA, 0x78, 0x25, 0x2E, 0x1C, 0xA6, 0xB4, 0xC6, 0xE8, 0xDD, 0x74, 0x1F, 0x4B, 0xBD, 0x8B, 0x8A, 0x70,
    0x3E, 0xB5, 0x66, 0x48, 0x03, 0xF6, 0x0E, 0x61, 0x35, 0x57, 0xB9, 0x86, 0xC1, 0x1D, 0x9E, 0xE1, 0xF8, 0x98, 0x11,
    0x69, 0xD9, 0x8E, 0x94, 0x9B, 0x1E, 0x87, 0xE9, 0xCE, 0x55, 0x28, 0xDF, 0x8C, 0xA1, 0x89, 0x0D, 0xBF, 0xE6, 0x42,
    0x68, 0x41, 0x99, 0x2D, 0x0F, 0xB0, 0x54, 0xBB, 0x16,
};

const uint8_t AES_RCON[11] = {0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1B, 0x36};

uint8_t aes_mul(uint8_t value, uint8_t factor) {
  uint8_t result = 0;
  while (factor != 0) {
    if ((factor & 1U) != 0)
      result ^= value;
    bool const high_bit = (value & 0x80U) != 0;
    value <<= 1;
    if (high_bit)
      value ^= 0x1BU;
    factor >>= 1;
  }
  return result;
}

void aes_add_round_key(uint8_t *state, const uint8_t *round_keys, uint8_t round) {
  const uint8_t *round_key = &round_keys[round * AES_BLOCK_SIZE];
  for (uint8_t i = 0; i < AES_BLOCK_SIZE; i++)
    state[i] ^= round_key[i];
}

void aes_sub_bytes(uint8_t *state) {
  for (uint8_t i = 0; i < AES_BLOCK_SIZE; i++)
    state[i] = AES_SBOX[state[i]];
}

void aes_shift_rows(uint8_t *state) {
  uint8_t tmp[AES_BLOCK_SIZE];
  memcpy(tmp, state, AES_BLOCK_SIZE);
  state[0] = tmp[0];
  state[4] = tmp[4];
  state[8] = tmp[8];
  state[12] = tmp[12];
  state[1] = tmp[5];
  state[5] = tmp[9];
  state[9] = tmp[13];
  state[13] = tmp[1];
  state[2] = tmp[10];
  state[6] = tmp[14];
  state[10] = tmp[2];
  state[14] = tmp[6];
  state[3] = tmp[15];
  state[7] = tmp[3];
  state[11] = tmp[7];
  state[15] = tmp[11];
}

void aes_mix_columns(uint8_t *state) {
  for (uint8_t column = 0; column < 4; column++) {
    uint8_t *col = &state[column * 4];
    uint8_t const a0 = col[0];
    uint8_t const a1 = col[1];
    uint8_t const a2 = col[2];
    uint8_t const a3 = col[3];
    col[0] = aes_mul(a0, 0x02) ^ aes_mul(a1, 0x03) ^ a2 ^ a3;
    col[1] = a0 ^ aes_mul(a1, 0x02) ^ aes_mul(a2, 0x03) ^ a3;
    col[2] = a0 ^ a1 ^ aes_mul(a2, 0x02) ^ aes_mul(a3, 0x03);
    col[3] = aes_mul(a0, 0x03) ^ a1 ^ a2 ^ aes_mul(a3, 0x02);
  }
}

void aes_expand_key(const uint8_t key[AES_KEY_SIZE], uint8_t round_keys[176]) {
  memcpy(round_keys, key, AES_KEY_SIZE);
  uint8_t bytes_generated = AES_KEY_SIZE;
  uint8_t rcon_index = 1;
  uint8_t temp[4];

  while (bytes_generated < 176) {
    for (uint8_t i = 0; i < 4; i++)
      temp[i] = round_keys[bytes_generated - 4 + i];
    if ((bytes_generated % AES_KEY_SIZE) == 0) {
      uint8_t const rotated = temp[0];
      temp[0] = AES_SBOX[temp[1]] ^ AES_RCON[rcon_index++];
      temp[1] = AES_SBOX[temp[2]];
      temp[2] = AES_SBOX[temp[3]];
      temp[3] = AES_SBOX[rotated];
    }
    for (uint8_t const value : temp) {
      round_keys[bytes_generated] = round_keys[bytes_generated - AES_KEY_SIZE] ^ value;
      bytes_generated++;
    }
  }
}

bool aes128_encrypt_block(const uint8_t in[AES_BLOCK_SIZE], const uint8_t key[AES_KEY_SIZE],
                          uint8_t out[AES_BLOCK_SIZE]) {
  uint8_t state[AES_BLOCK_SIZE];
  uint8_t round_keys[176];
  memcpy(state, in, AES_BLOCK_SIZE);
  aes_expand_key(key, round_keys);

  aes_add_round_key(state, round_keys, 0);
  for (uint8_t round = 1; round < 10; round++) {
    aes_sub_bytes(state);
    aes_shift_rows(state);
    aes_mix_columns(state);
    aes_add_round_key(state, round_keys, round);
  }
  aes_sub_bytes(state);
  aes_shift_rows(state);
  aes_add_round_key(state, round_keys, 10);
  memcpy(out, state, AES_BLOCK_SIZE);
  return true;
}
}  // namespace
#endif

    uint16_t computeCrc(uint8_t data, uint16_t crc = 0) {
        crc ^= data;
        for (int i = 0; i < 8; ++i) {
            unsigned int remainder = (crc & 1) ? CRC_POLYNOMIAL_CCITT : 0;
            crc = (crc >> 1) ^ remainder;
        }
        return crc;
    }

    /*
    Returns the CRC value for the given data frame.
    Used for whole io-homecontrol frames integrity check
    */
    uint16_t radioPacketComputeCrc(uint8_t *buffer, uint8_t bufferLength) {
        uint16_t crc = 0;

        for (uint8_t i=0; i<bufferLength; i++)
            crc = computeCrc(buffer[i], crc);

        return crc;
    }

    /*
    Returns the CRC value for the given data frame.
    Used for whole io-homecontrol frames integrity check
    */
    uint16_t radioPacketComputeCrc(std::vector<uint8_t>& buffer) {
        uint16_t crc = 0;

        for (uint8_t buf : buffer)
            crc = computeCrc(buf, crc);

        return crc;
    }

    std::tuple<uint8_t, uint8_t> computeChecksum(uint8_t frame_byte, uint8_t chksum1, uint8_t chksum2) {
        uint8_t tmpchksum = frame_byte ^ chksum2;
        chksum2 = ((chksum1 & 0x7f)<<1) & 0xff;
        if (tmpchksum >= 0x80)
            chksum2 |= 1;

        if ((chksum1 & 0x80) == 0)
            return std::make_tuple(chksum2, (tmpchksum<<1)&0xff);

        return std::make_tuple(chksum2^0x55, ((tmpchksum<<1)^0x5b)&0xff);
    }

    std::vector<uint8_t> constructInitialValue(const std::vector<uint8_t>& frame_data, const uint8_t *challenge = nullptr, const uint8_t *sequence_number = nullptr) {
        if (!challenge && !sequence_number) {
            ESP_LOGE(TAG, "Cannot create initial value: no mode selected");
            return {};
        }

        std::vector<uint8_t> initial_value(16, 0);
        initial_value[8] = 0;
        initial_value[9] = 0;
        size_t i = 0;
        while (i < frame_data.size()) {
            std::tie(initial_value[8], initial_value[9]) = computeChecksum(frame_data[i], initial_value[8], initial_value[9]);
            if (i < 8)
                initial_value[i] = frame_data[i];
            i++;
        }

        if (i < 8)
            for (size_t j = i; j < 8; j++)
                initial_value[j] = 0x55;

        if (!challenge && sequence_number) {
            for (i = 12; i < 16; i++)
                initial_value[i] = 0x55;

            initial_value[10] = sequence_number[0];
            initial_value[11] = sequence_number[1];
        }
        else if (challenge) {
            for (i = 10; i < 16; i++)
                initial_value[i] = challenge[i - 10];
        }

        return initial_value;
    }

/*
    Calculate HMAC using as input:
    - Packet Sequence Number
    - Controller key in clear
    - frame data starting from Command byte
*/
    void create_1W_hmac(uint8_t *hmac, const uint8_t *seq_number, uint8_t *controller_key, const std::vector<uint8_t>& frame_data) {
        std::vector<uint8_t> iv;
        iv = constructInitialValue(frame_data, nullptr, seq_number);

        #if defined(ESP8266)
            aes128.setKey(controller_key, 16);
            aes128.encryptBlock(hmac, iv.data());
        #elif defined(ESP32)
            aes128_encrypt_block(iv.data(), controller_key, hmac);
        #endif

    }

/*
    Encrypt (or decrypt if called with encrypted) the transmitted key using as input:
    - Node address
    - Key in clear (or encrypted to decrypt)
*/
    void encrypt_1W_key(const uint8_t *node_address, uint8_t *key) {
        uint8_t btransfer[16];

        hexStringToBytes(transfer_key, btransfer);

        std::vector<uint8_t> iv(16, 0);
        for (int i = 0; i < 13; i += 3) {
            iv[i] = node_address[0];
            iv[i + 1] = node_address[1];
            iv[i + 2] = node_address[2];
        }
        iv[15] = node_address[0];

        #if defined(ESP8266)
    //  Use CTR encryption instead of AES. It includes xor with the key
            ctraes128.setKey(btransfer, 16);
            ctraes128.setIV(iv.data(), 16);
            ctraes128.setCounterSize(4);
            ctraes128.encrypt(key, key, 16);
        #elif defined(ESP32)
            //  One 16-byte CFB block: the key XORed with AES(IV) under transfer_key
            //  (laberning's crypt_1w_key()). The same call decrypts.
            uint8_t encrypted_iv[16];
            aes128_encrypt_block(iv.data(), btransfer, encrypted_iv);
            for (int i = 0; i < 16; ++i)
                key[i] ^= encrypted_iv[i];
        #endif
    }

/*
    2W pairing and control crypto (see the header comment). ESP32 only: this
    project targets the ESP32 (LilyGO T3 LoRa32). Unlike the 1W functions
    above (ported near-verbatim from upstream, which also supports the
    ESP8266), these use the AES-128 block function above directly.
*/
#if defined(ESP32)
/*
    Builds the 16-byte KEY_TRANSFERT (0x32) payload sent after a device's
    CHALLENGE_REQUEST (0x3C) 6-byte challenge, during bonding's key-exchange
    phase. IV = constructInitialValue({0x31}, challenge): the data part is
    the single command byte of the KEY_INIT (0x31) that opened the exchange,
    as in laberning/home_io_control's create_key_transfer().
    AES-ECB encrypted under the fixed, public transfer_key, then XORed with
    the real per-installation system_key - this is what actually transfers
    the secret (transfer_key only obfuscates it in transit; the device
    recovers system_key by performing the identical AES-ECB encryption
    itself with the transfer_key it already knows, then XORing that against
    what it received).
*/
    void build_key_transfert_response(const uint8_t *motor_challenge, const uint8_t *system_key, uint8_t *out_response16) {
        uint8_t btransfer[16];
        hexStringToBytes(transfer_key, btransfer);

        const std::vector<uint8_t> frame_data = {0x31};
        std::vector<uint8_t> iv = constructInitialValue(frame_data, motor_challenge, nullptr);

        uint8_t encrypted[16];
        aes128_encrypt_block(iv.data(), btransfer, encrypted);

        for (int i = 0; i < 16; i++)
            out_response16[i] = encrypted[i] ^ system_key[i];
    }

/*
    Builds a 6-byte CHALLENGE_ANSWER (0x3D) payload authenticating whichever
    command was last sent, in response to a device's CHALLENGE_REQUEST
    (0x3C) 6-byte challenge. Encrypted under the real per-installation
    system_key established at bonding time, NOT transfer_key.
*/
    void build_challenge_answer(uint8_t last_sent_cmd, const std::vector<uint8_t>& last_sent_data, const uint8_t *challenge, const uint8_t *system_key, uint8_t *out_answer6) {
        std::vector<uint8_t> frame_data;
        frame_data.push_back(last_sent_cmd);
        frame_data.insert(frame_data.end(), last_sent_data.begin(), last_sent_data.end());
        std::vector<uint8_t> iv = constructInitialValue(frame_data, challenge, nullptr);

        uint8_t encrypted[16];
        aes128_encrypt_block(iv.data(), system_key, encrypted);

        for (int i = 0; i < 6; i++)
            out_answer6[i] = encrypted[i];
    }
#endif
}
