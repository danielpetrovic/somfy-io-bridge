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

// Trimmed port of upstream's iohcRemote1W (renamed iohc_remote1w to fit this
// component's flat-directory naming convention - see iohc.h). Upstream's
// class is a singleton that owns a JSON-loaded (LittleFS + ArduinoJson) list
// of many virtual remotes, plus MQTT/webserver publishing hooks. None of
// that fits ESPHome: here, each ESPHome `cover:` entry gets its own
// IOHCRemote1W instance (one virtual remote identity per physical motor,
// exactly like upstream's own one-entry-per-bonded-device model - see
// addRemote() upstream), configured from YAML instead of a JSON file, with
// its bonded identity (node address + key) and sequence number persisted via
// Arduino's Preferences (the same NVS wrapper upstream's own
// nvs_helpers.cpp uses) instead of a JSON file + separate NVS calls.
//
// Frame-building logic (forgePacket, the Open/Close/Stop/Position/Add/Pair/
// Remove cases) is ported near-verbatim from iohcRemote1W::cmd() - only the
// persistence and multi-remote bookkeeping around it changed.

#ifndef IOHC_REMOTE1W_H
#define IOHC_REMOTE1W_H

#include <Preferences.h>
#include <string>
#include "iohcRadio.h"
#include "iohcPacket.h"
#include "iohc_blind_position.h"

namespace IOHC {

    enum class RemoteButton {
        Pair,
        Add,
        Remove,
        Open,
        Close,
        Stop,
        Position,
        // "My"/favorite position while idle - NOT the same as Stop. Two
        // patterns, selected per cover via my_pattern_extended_ below (see
        // IOHCRemote1W::set_my_pattern_extended()):
        // - simple (main=0xd8, single 14-byte p0x00_14 frame, no companion):
        //   matches laberning/home_io_control and nicolas5000/io-rts-esp32
        //   byte-for-byte, and is what a plain roller shutter (no tilt)
        //   needs.
        // - extended (16-byte main=0xD200 trigger + CMD 0x20 companion burst,
        //   _p0x00_16/_p0x20_16): captured from a physical Situo driving a
        //   tilt-capable blind (GitHub issue #1); it recalls height AND tilt,
        //   which the simple pattern does not.
        // Each pattern works for its own device type. The extended pattern
        // did not work on plain shutters (cause unknown), which is why the
        // default follows the cover's device_class.
        Vent,
        // 0x1E: identify/locate. No physical remote has this button; hubs
        // send it over 2W. Overkiz exposes it as 3 separate actions
        // (identify/startIdentify/stopIdentify, see pyoverkiz's command
        // enum), matched 1:1 here.
        Identify,
        StartIdentify,
        StopIdentify,
        // The "Program (1W)" button's entry point. Add (0x30) and Remove
        // (0x39) are not a motor-side toggle: they are two distinct
        // commands, each doing what its name says (as in upstream). A
        // physical remote decides from its own remembered pairing status
        // which one to send when PROG is pressed, since it cannot query the
        // motor. Prog does the same with the persisted paired_ flag.
        Prog,
        // The "Program (2W)" button's entry point. Not a 1W frame at all:
        // the enum is only the button-type selection, the way Vent also
        // triggers cover logic beyond a raw command. See
        // IOHCCover::press_prog2w() and IOHC::IOHCController2W.
        Prog2W,
        // "Set My" button's entry point (GitHub issue #1) - reprograms the
        // motor's own stored My/favorite position (height, and tilt where
        // applicable) to wherever the shutter is currently physically
        // sitting. Somfy's own terminology: their consumer FAQ titles this
        // "set the my favourite position"; their installer guides also use
        // "programmed"/"record"/"modify" for the same action - "Set" was
        // chosen as the closest match to their most prominent official
        // wording. No "(1W)" suffix: only Program has a 2W counterpart that
        // needs telling apart. No position argument is sent (the motor
        // samples its own current physical state, nothing is transmitted) -
        // so the desired position must already be commanded via the normal
        // controls before pressing this. Transmit-only, no cover state side
        // effects. Two patterns, same my_pattern_extended_ toggle as Vent:
        // - extended: same trigger + start-marker frames as Vent, then a
        //   sustained CMD 0x20 stepping burst (steps 0x02-0x16) before the
        //   release, as captured from a Situo reprogramming a tilt-capable
        //   blind (GitHub issue #1).
        // - simple: the same start-marker/stepping/release burst (steps
        //   0x02-0x16), but the trigger is main=0xd2 (the Stop value), not
        //   main=0xd8 (Vent/My's value), as captured from a Situo
        //   reprogramming My on a plain shutter. Do not pair this burst with
        //   main=0xd8: that combination clears the motor's stored My
        //   position. Repeating separately forged frames, or resending one
        //   frame via repeat/repeatTime, reprograms nothing.
        //
        // Both patterns send every frame 4 times (repeat=3), as a Situo
        // does, not forge_packet()'s default 5 (repeat=4): with 5, Set My
        // fails on some battery motors even with the same frame content.
        SetMy,
    };

    // One virtual remote identity, bonded 1:1 with one physical motor.
    // Broadcast "type" is the device-class group the motor listens on (see
    // sDevicesType in iohc_utils.h) - default 0 ("All") matches upstream's
    // own addRemote() default, confirmed working for Add/Remove against
    // real shutter motors. Deliberately YAML-configurable (not hardcoded)
    // in case a different device type ever needs a different group.
    class IOHCRemote1W {
    public:
        // pref_namespace must be unique per cover (e.g. the cover's object_id)
        // so each motor's bonded identity/sequence persists independently.
        //
        // fixed_node_hex/fixed_key_hex (6/32 hex chars) are optional. If both
        // are given, this identity comes straight from YAML/secrets.yaml
        // instead of being randomly generated into this board's own flash -
        // the point being that a replacement board flashed with the same
        // config reproduces the exact same bonded identity, so motors still
        // recognize it and nothing needs re-pairing. If left empty (the
        // original behavior), a random identity is generated on first boot
        // and persists only in this board's NVS - fine until the board dies.
        void begin(iohcRadio *radio, const std::string &pref_namespace, const std::string &fixed_node_hex = "",
                   const std::string &fixed_key_hex = "");

        void set_travel_time_open(uint32_t seconds) { position_tracker_.setTravelTimeOpen(seconds); }
        void set_travel_time_close(uint32_t seconds) { position_tracker_.setTravelTimeClose(seconds); }
        void set_type(uint8_t type) { type_ = type; }
        void set_manufacturer(uint8_t manufacturer) { manufacturer_ = manufacturer; }
        // Selects which real-hardware-confirmed My/Set My wire pattern this
        // motor needs - see RemoteButton::Vent/SetMy's own comments above
        // for what each does and why both are real. Resolved by the cover
        // config layer (device_class, or an explicit override) before this
        // is ever called - see cover/__init__.py's my_pattern option.
        void set_my_pattern_extended(bool extended) { my_pattern_extended_ = extended; }

        bool is_paired() const { return paired_; }
        BlindPosition &position_tracker() { return position_tracker_; }

        // This virtual remote's own address. A 2W motor echoes the address of
        // whichever remote commanded it last in its status answer ("Commander"),
        // so after one of our commands that field equals this address.
        const address &node() const { return node_; }
        // Time of the last cmd() call (any button), in ms since boot; 0 until
        // the first one. Only used to log how long a status answer took.
        uint32_t last_cmd_ms() const { return last_cmd_ms_; }

        // percent is only used for RemoteButton::Position (0-100).
        void cmd(RemoteButton button, int percent = -1);
        // Sends the same command again (Open, Close or Position only) without
        // touching the position estimate. Used by the cover's confirm-and-resend.
        void cmd_resend(RemoteButton button, int percent = -1);

    private:
        void forge_packet(iohcPacket *packet);
        void load_or_generate_identity();
        void bump_and_persist_sequence();

        iohcRadio *radio_{};
        Preferences prefs_;
        std::string pref_namespace_;
        bool has_fixed_identity_{false};

        address node_{};      // our virtual remote's own address (Source)
        uint8_t key_[16]{};    // shared session key, established at Add time
        uint16_t sequence_{1};
        uint32_t last_cmd_ms_{0};
        bool suppress_tracker_{false};
        uint8_t type_{0};
        uint8_t manufacturer_{2}; // 2 = Somfy, matches upstream's own default
        bool paired_{false};
        // true (extended) is only a fallback if set_my_pattern_extended() is
        // never called - the cover config layer always resolves and sets an
        // explicit value (see set_my_pattern_extended() above), so this
        // default should never actually matter in practice.
        bool my_pattern_extended_{true};

        BlindPosition position_tracker_{};
    };
}
#endif
