#pragma once

#include "core/Parameters.h"
#include "core/Version.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Action mode for console MUTE, SOLO, and SNAP keys in GLOBAL CONFIG.
enum class KeySwitchMode : uint8_t {
    Momentary = 0, // Active only while key is held
    Latching = 1   // Key press latches state / recalls slot
};

// External MIDI System Real-Time clock sync mode (TRS, USB-C, and BLE-MIDI).
enum class ClockSyncMode : uint8_t {
    Auto = 0,     // Lock automatically to incoming 24-PPQN MIDI clock; internal BPM fallback
    Internal = 1, // Ignore incoming MIDI clock and run on internal master clock
};

// External MIDI System Real-Time Start/Continue/Stop (0xFA / 0xFB / 0xFC) transport behavior.
enum class MidiTransportMode : uint8_t {
    Off = 0,       // Ignore 0xFA/0xFB/0xFC transport; drone & bar phase stay uninterrupted
    PhaseOnly = 1, // 0xFA Start resets Beat-1 bar phase; PLAY/STOP audio output stays independent
    RunStop = 2,   // 0xFA/0xFB starts audio output (masterRun=true); 0xFC stops audio output
};

// Modular external MIDI Note & Trigger routing (TRS MIDI In, USB-C MIDI, and BLE-MIDI).
enum class MidiNoteMode : uint8_t {
    ChordGate = 0,  // Default: transpose KNOB 1-4 interval cluster gated together
    ChordDrone = 1, // Transpose KNOB 1-4 interval cluster continuously (voices stay droning)
    PolyHocket = 2, // 4-voice polyphonic + round-robin hocketing (OSC 1->2->3->4)
    PingVoices = 3, // 4-voice trigger/drum strike (note % 4 -> OSC 1..4, keeps KNOB 1-4 Hz)
    FourChGate = 4, // 4-track multi-timbral gate: CH N..N+3 -> OSC 1..4 independently
    ClockOnly = 5,  // Ignore MIDI notes (pure panel drone; MIDI Clock & Run/Stop still work)
    Count = 6,
};

inline constexpr uint8_t kNumMidiNoteModes = static_cast<uint8_t>(MidiNoteMode::Count);

inline constexpr std::array<const char*, kNumMidiNoteModes> kMidiNoteModeLabels = {
    "CHORD GATE", "CHORD DRONE", "POLY HOCKET", "PING 1-4", "4-CH GATE", "CLOCK ONLY",
};

// Finger force needed to sweep the analog carbon-pill keys from feather touch to 100% pressure.
// `Medium` is the hardware-calibrated default; lighter settings reach full pressure sooner.
enum class PressureTouch : uint8_t {
    VeryLight = 0,
    Light = 1,
    Medium = 2,
    Firm = 3,
    VeryFirm = 4,
};

inline constexpr uint8_t kNumPressureTouchLevels = 5u;

inline constexpr std::array<const char*, kNumPressureTouchLevels> kPressureTouchLabels = {
    "VERY HIGH", "HIGH", "MEDIUM", "LOW", "VERY LOW",
};

// Canonical Ruido firmware release version & FM-1 OTA package identity (`FM-1_312`).
inline constexpr char kRuidoVersionStr[] = RUIDO_VERSION_STR;
inline constexpr char kRuidoPackageIdStr[] = RUIDO_PACKAGE_ID_STR;

// Active sub-screen inside the right-panel GLO `GLOBAL CONFIG` overlay.
inline constexpr uint8_t kFactoryResetConfirmTicks = 24u; // 6 CW detents (24 X4 quadrature ticks)

enum class ConfigSubView : uint8_t {
    List = 0,
    FactoryResetConfirm = 1,
    CleanInitConfirm = 2,
    FactoryResetDone = 3,
    CleanInitDone = 4,
    Credits = 5,
};

constexpr bool isResetConfirmSubView(ConfigSubView v) noexcept {
    return v == ConfigSubView::FactoryResetConfirm || v == ConfigSubView::CleanInitConfirm;
}

constexpr bool isResetDoneSubView(ConfigSubView v) noexcept {
    return v == ConfigSubView::FactoryResetDone || v == ConfigSubView::CleanInitDone;
}

inline constexpr uint8_t kDefaultMidiLpgDecayCc72 = 57u; // ~120 ms organic vactrol tail
inline constexpr float kMinMidiLpgDecaySec = 0.015f;
inline constexpr float kMaxMidiLpgDecaySec = 1.50f;

inline float midiLpgDecayCc72ToSec(uint8_t value) noexcept {
    // 15 ms (val 0) -> ~120 ms (val 57) -> 1500 ms (val 127), logarithmic vactrol curve
    const float u = static_cast<float>(value & 0x7Fu) * (1.0f / 127.0f);
    constexpr float kSpanOct = cxLog2Pos(kMaxMidiLpgDecaySec / kMinMidiLpgDecaySec);
    return clampf(kMinMidiLpgDecaySec * fastExp2(u * kSpanOct), kMinMidiLpgDecaySec,
                  kMaxMidiLpgDecaySec);
}

constexpr const char* midiTransportShortLabel(MidiTransportMode mode) noexcept {
    switch (mode) {
    case MidiTransportMode::Off:
        return "OFF";
    case MidiTransportMode::PhaseOnly:
        return "BEAT 1";
    case MidiTransportMode::RunStop:
        return "SYNC";
    }
    return "OFF";
}

// Scalable descriptor IDs for the right-panel GLO vertical GLOBAL CONFIG list menu (9 rows:
// keeps MIDI Clock, Run/Stop, and Channel discoverable in GLO while synced 1-to-1 with SEQ).
enum class ConfigItemId : uint8_t {
    OutputRouting = 0,
    PressureTouch = 1,
    MuteMode = 2,
    SnapMode = 3,
    ClockSync = 4,
    MidiTransport = 5,
    MidiChannel = 6,
    FactoryReset = 7,
    Credits = 8,
    Count = 9
};

inline constexpr size_t kNumGlobalConfigItems = static_cast<size_t>(ConfigItemId::Count);

constexpr bool isGlobalConfigActionItem(ConfigItemId id) noexcept {
    return id == ConfigItemId::FactoryReset || id == ConfigItemId::Credits;
}

inline constexpr std::array<const char*, 17> kMidiChannelLabels = {
    "OMNI", "CH 1",  "CH 2",  "CH 3",  "CH 4",  "CH 5",  "CH 6",  "CH 7",  "CH 8",
    "CH 9", "CH 10", "CH 11", "CH 12", "CH 13", "CH 14", "CH 15", "CH 16",
};

struct GlobalConfigState {
    KeySwitchMode muteMode = KeySwitchMode::Latching;
    KeySwitchMode snapMode = KeySwitchMode::Latching;
    ClockSyncMode clockSync = ClockSyncMode::Auto;
    MidiTransportMode midiTransport = MidiTransportMode::Off;
    uint8_t midiChannel = 0u; // 0 = OMNI, 1..16 = MIDI Channel 1..16
    MidiNoteMode midiNoteMode = MidiNoteMode::ChordGate;
    uint8_t midiLpgDecayCc72 = kDefaultMidiLpgDecayCc72; // 0..127 -> 15 ms..1.5 s vactrol tail
    PressureTouch pressureTouch = PressureTouch::Medium;
};

// Returns true when an incoming MIDI status byte matches `midiChannel` (0 = OMNI, 1..16 = CH 1..16;
// 0xF0..0xFF System Common & System Real-Time messages are channel-less per MIDI 1.0 spec).
constexpr bool acceptsMidiChannel(uint8_t configuredChannel, uint8_t statusByte) noexcept {
    if (statusByte >= 0xF0u || configuredChannel == 0u || configuredChannel > 16u) {
        return true;
    }
    if (statusByte < 0x80u) {
        return false;
    }
    return static_cast<uint8_t>((statusByte & 0x0Fu) + 1u) == configuredChannel;
}

constexpr const char* globalConfigItemLabel(ConfigItemId id) noexcept {
    switch (id) {
    case ConfigItemId::OutputRouting:
        return "Output Routing";
    case ConfigItemId::MuteMode:
        return "Mute Mode";
    case ConfigItemId::SnapMode:
        return "Scene Mode";
    case ConfigItemId::PressureTouch:
        return "Key Sensitivity";
    case ConfigItemId::ClockSync:
        return "MIDI Clock In";
    case ConfigItemId::MidiTransport:
        return "MIDI Run/Stop";
    case ConfigItemId::MidiChannel:
        return "MIDI Channel In";
    case ConfigItemId::FactoryReset:
        return "Factory Reset";
    case ConfigItemId::Credits:
        return "About";
    case ConfigItemId::Count:
        break;
    }
    return "";
}

constexpr int32_t globalConfigMaxIndex(ConfigItemId id) noexcept {
    switch (id) {
    case ConfigItemId::OutputRouting:
    case ConfigItemId::MuteMode:
    case ConfigItemId::SnapMode:
    case ConfigItemId::ClockSync:
        return 1;
    case ConfigItemId::MidiTransport:
        return 2;
    case ConfigItemId::MidiChannel:
        return 16;
    case ConfigItemId::PressureTouch:
        return static_cast<int32_t>(kNumPressureTouchLevels) - 1;
    case ConfigItemId::FactoryReset:
    case ConfigItemId::Credits:
    case ConfigItemId::Count:
        break;
    }
    return 0;
}

constexpr int32_t globalConfigGetIndex(ConfigItemId id, const GlobalConfigState& config,
                                       const GlobalParams& global) noexcept {
    switch (id) {
    case ConfigItemId::OutputRouting:
        return global.monoCollapse ? 1 : 0;
    case ConfigItemId::MuteMode:
        return (config.muteMode == KeySwitchMode::Latching) ? 1 : 0;
    case ConfigItemId::SnapMode:
        return (config.snapMode == KeySwitchMode::Latching) ? 1 : 0;
    case ConfigItemId::PressureTouch: {
        const auto raw = static_cast<uint8_t>(config.pressureTouch);
        return (raw < kNumPressureTouchLevels) ? static_cast<int32_t>(raw)
                                               : static_cast<int32_t>(PressureTouch::Medium);
    }
    case ConfigItemId::ClockSync:
        return (config.clockSync == ClockSyncMode::Internal) ? 0 : 1;
    case ConfigItemId::MidiTransport:
        return static_cast<int32_t>(config.midiTransport);
    case ConfigItemId::MidiChannel:
        return static_cast<int32_t>((config.midiChannel <= 16u) ? config.midiChannel : 0u);
    case ConfigItemId::FactoryReset:
    case ConfigItemId::Credits:
    case ConfigItemId::Count:
        break;
    }
    return 0;
}

inline bool globalConfigSetIndex(ConfigItemId id, int32_t idx, GlobalConfigState& config,
                                 GlobalParams& global) noexcept {
    switch (id) {
    case ConfigItemId::OutputRouting: {
        const bool nextMono = (idx > 0);
        const bool changed = (global.monoCollapse != nextMono);
        global.monoCollapse = nextMono;
        return changed;
    }
    case ConfigItemId::MuteMode: {
        const KeySwitchMode next = (idx > 0) ? KeySwitchMode::Latching : KeySwitchMode::Momentary;
        const bool changed = (config.muteMode != next);
        config.muteMode = next;
        return changed;
    }
    case ConfigItemId::SnapMode: {
        const KeySwitchMode next = (idx > 0) ? KeySwitchMode::Latching : KeySwitchMode::Momentary;
        const bool changed = (config.snapMode != next);
        config.snapMode = next;
        return changed;
    }
    case ConfigItemId::PressureTouch: {
        const int32_t maxIdx = static_cast<int32_t>(kNumPressureTouchLevels) - 1;
        const auto next =
            static_cast<PressureTouch>((idx <= 0) ? 0 : ((idx > maxIdx) ? maxIdx : idx));
        const bool changed = (config.pressureTouch != next);
        config.pressureTouch = next;
        return changed;
    }
    case ConfigItemId::ClockSync: {
        const ClockSyncMode next = (idx > 0) ? ClockSyncMode::Auto : ClockSyncMode::Internal;
        const bool changed = (config.clockSync != next);
        config.clockSync = next;
        return changed;
    }
    case ConfigItemId::MidiTransport: {
        const MidiTransportMode next = (idx <= 0)   ? MidiTransportMode::Off
                                       : (idx == 1) ? MidiTransportMode::PhaseOnly
                                                    : MidiTransportMode::RunStop;
        const bool changed = (config.midiTransport != next);
        config.midiTransport = next;
        return changed;
    }
    case ConfigItemId::MidiChannel: {
        const auto next = static_cast<uint8_t>((idx <= 0) ? 0 : ((idx > 16) ? 16 : idx));
        const bool changed = (config.midiChannel != next);
        config.midiChannel = next;
        return changed;
    }
    case ConfigItemId::FactoryReset:
    case ConfigItemId::Credits:
    case ConfigItemId::Count:
        break;
    }
    return false;
}

constexpr const char* globalConfigValueLabel(ConfigItemId id, const GlobalConfigState& config,
                                             const GlobalParams& global) noexcept {
    switch (id) {
    case ConfigItemId::OutputRouting:
        return global.monoCollapse ? "MONO" : "STEREO";
    case ConfigItemId::MuteMode:
        return (config.muteMode == KeySwitchMode::Latching) ? "LATCHING" : "MOMENTARY";
    case ConfigItemId::SnapMode:
        return (config.snapMode == KeySwitchMode::Latching) ? "LATCHING" : "MOMENTARY";
    case ConfigItemId::PressureTouch: {
        const auto raw = static_cast<uint8_t>(config.pressureTouch);
        return kPressureTouchLabels[(raw < kNumPressureTouchLevels)
                                        ? raw
                                        : static_cast<uint8_t>(PressureTouch::Medium)];
    }
    case ConfigItemId::ClockSync:
        return (config.clockSync == ClockSyncMode::Internal) ? "OFF" : "AUTO";
    case ConfigItemId::MidiTransport:
        return midiTransportShortLabel(config.midiTransport);
    case ConfigItemId::MidiChannel: {
        const uint8_t ch = (config.midiChannel <= 16u) ? config.midiChannel : 0u;
        return kMidiChannelLabels[ch];
    }
    case ConfigItemId::FactoryReset:
        return "RESET >";
    case ConfigItemId::Credits:
        return "v" RUIDO_VERSION_STR " >";
    case ConfigItemId::Count:
        break;
    }
    return "";
}

// IEEE 802.3 CRC-32 helper shared by FM-1 NVS `PatchSnapshot` (`slot_*`) and `DeviceSettingsBlob`
// (`settings_*`) payloads so corrupted flash sectors fall back cleanly without crashing boot.
inline constexpr uint32_t computeCrc32Bytes(const uint8_t* bytes, size_t length) noexcept {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0u; i < length; ++i) {
        crc ^= static_cast<uint32_t>(bytes[i]);
        for (uint8_t b = 0u; b < 8u; ++b) {
            const uint32_t mask = 0u - (crc & 1u);
            crc = (crc >> 1u) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

// CRC-verified 16-byte device configuration payload for `zvenson/dinghy` `settings_*` NVS storage
// (`USR` partition `0xEA000 - 0xFC000`). Pure POD; zero raw SPI flash register access in `src/`.
struct DeviceSettingsBlob {
    uint32_t crc32 = 0u;
    uint8_t version = 1u;
    uint8_t activeSnapshotSlot = 0u;
    uint8_t keyboardModel = 0u;
    uint8_t configFlags = 0u;
    uint16_t masterTrimQ16 = 55705u;
    uint16_t internalBpmTenths = 1200u;
    uint8_t midiChannel = 0u;
    uint8_t pressureTouchPlus1 = 0u; // 0 = legacy blob (Medium), 1..5 = PressureTouch + 1
    uint8_t midiNoteMode = 0u;       // v2 (flag bit 3 = 1): 0..5 MidiNoteMode (0 = ChordGate)
    uint8_t midiLpgDecayPlus1 = 0u;  // 0 = legacy default (57), 1..128 = midiLpgDecayCc72 + 1
};
static_assert(sizeof(DeviceSettingsBlob) == 16u, "DeviceSettingsBlob must be 16 bytes");
static_assert(__is_trivially_copyable(DeviceSettingsBlob),
              "DeviceSettingsBlob must remain trivially copyable");

inline DeviceSettingsBlob encodeDeviceSettings(const GlobalConfigState& config,
                                               const GlobalParams& global, KeyboardModel model,
                                               uint8_t activeSlot,
                                               float internalBpm = kDefaultClockBpm) noexcept {
    DeviceSettingsBlob blob{};
    blob.version = 1u;
    blob.activeSnapshotSlot = static_cast<uint8_t>(activeSlot & 3u);
    const auto rawModel = static_cast<uint8_t>(model);
    blob.keyboardModel = (rawModel < static_cast<uint8_t>(KeyboardModel::Count)) ? rawModel : 0u;
    uint8_t flags = 0u;
    if (global.monoCollapse) {
        flags |= (1u << 0u);
    }
    if (global.pitchPressureMode) {
        flags |= (1u << 1u);
    }
    if (config.muteMode == KeySwitchMode::Latching) {
        flags |= (1u << 2u);
    }
    flags |= (1u << 3u); // Marks v2 MidiNoteMode enum ordering (0 = ChordGate .. 5 = ClockOnly)
    if (config.snapMode == KeySwitchMode::Latching) {
        flags |= (1u << 4u);
    }
    if (config.clockSync == ClockSyncMode::Internal) {
        flags |= (1u << 5u);
    }
    const uint8_t transportBits = (config.midiTransport == MidiTransportMode::RunStop)     ? 2u
                                  : (config.midiTransport == MidiTransportMode::PhaseOnly) ? 1u
                                                                                           : 0u;
    flags |= static_cast<uint8_t>(transportBits << 6u);
    blob.configFlags = flags;
    blob.masterTrimQ16 =
        static_cast<uint16_t>(clampf(global.masterTrim, 0.0f, 1.0f) * 65535.0f + 0.5f);
    blob.internalBpmTenths = static_cast<uint16_t>(
        clampf(internalBpm, kMinInternalClockBpm, kMaxInternalClockBpm) * 10.0f + 0.5f);
    blob.midiChannel = (config.midiChannel <= 16u) ? config.midiChannel : 0u;
    const auto rawTouch = static_cast<uint8_t>(config.pressureTouch);
    blob.pressureTouchPlus1 = static_cast<uint8_t>(
        ((rawTouch < kNumPressureTouchLevels) ? rawTouch
                                              : static_cast<uint8_t>(PressureTouch::Medium)) +
        1u);
    const auto rawNoteMode = static_cast<uint8_t>(config.midiNoteMode);
    blob.midiNoteMode = (rawNoteMode < kNumMidiNoteModes) ? rawNoteMode : 0u;
    blob.midiLpgDecayPlus1 = static_cast<uint8_t>((config.midiLpgDecayCc72 & 0x7Fu) + 1u);
    const auto* payload = reinterpret_cast<const uint8_t*>(&blob) + sizeof(uint32_t);
    blob.crc32 = computeCrc32Bytes(payload, sizeof(DeviceSettingsBlob) - sizeof(uint32_t));
    return blob;
}

inline bool verifyDeviceSettingsCrc(const DeviceSettingsBlob& blob) noexcept {
    if (blob.version != 1u) {
        return false;
    }
    const auto* payload = reinterpret_cast<const uint8_t*>(&blob) + sizeof(uint32_t);
    return blob.crc32 == computeCrc32Bytes(payload, sizeof(DeviceSettingsBlob) - sizeof(uint32_t));
}

inline bool decodeDeviceSettings(const DeviceSettingsBlob& blob, GlobalConfigState& outConfig,
                                 GlobalParams& inOutGlobal, KeyboardModel& outModel,
                                 uint8_t& outActiveSlot, float* outInternalBpm = nullptr) noexcept {
    if (!verifyDeviceSettingsCrc(blob)) {
        return false;
    }
    outActiveSlot = static_cast<uint8_t>(blob.activeSnapshotSlot & 3u);
    outModel = (blob.keyboardModel < static_cast<uint8_t>(KeyboardModel::Count))
                   ? static_cast<KeyboardModel>(blob.keyboardModel)
                   : KeyboardModel::LiveMixer;
    inOutGlobal.monoCollapse = (blob.configFlags & (1u << 0u)) != 0u;
    inOutGlobal.pitchPressureMode = (blob.configFlags & (1u << 1u)) != 0u;
    outConfig.muteMode = ((blob.configFlags & (1u << 2u)) != 0u) ? KeySwitchMode::Latching
                                                                 : KeySwitchMode::Momentary;
    outConfig.snapMode = ((blob.configFlags & (1u << 4u)) != 0u) ? KeySwitchMode::Latching
                                                                 : KeySwitchMode::Momentary;
    outConfig.clockSync =
        ((blob.configFlags & (1u << 5u)) != 0u) ? ClockSyncMode::Internal : ClockSyncMode::Auto;
    const uint8_t rawTransport = static_cast<uint8_t>((blob.configFlags >> 6u) & 0x03u);
    outConfig.midiTransport = (rawTransport == 2u)   ? MidiTransportMode::RunStop
                              : (rawTransport == 1u) ? MidiTransportMode::PhaseOnly
                                                     : MidiTransportMode::Off;
    outConfig.midiChannel = (blob.midiChannel <= 16u) ? blob.midiChannel : 0u;
    outConfig.pressureTouch =
        (blob.pressureTouchPlus1 >= 1u && blob.pressureTouchPlus1 <= kNumPressureTouchLevels)
            ? static_cast<PressureTouch>(blob.pressureTouchPlus1 - 1u)
            : PressureTouch::Medium;
    if ((blob.configFlags & (1u << 3u)) != 0u) {
        outConfig.midiNoteMode = (blob.midiNoteMode < kNumMidiNoteModes)
                                     ? static_cast<MidiNoteMode>(blob.midiNoteMode)
                                     : MidiNoteMode::ChordGate;
    } else {
        // Migrate legacy v1 NVS enum ordering: {0:Off->ChordGate, 1:FourChGate, 2:ChordDrone,
        // 3:ChordGate, 4:PolyHocket, 5:PingVoices}
        static constexpr std::array<MidiNoteMode, 6> kLegacyV1NoteModeMap = {
            MidiNoteMode::ChordGate, MidiNoteMode::FourChGate, MidiNoteMode::ChordDrone,
            MidiNoteMode::ChordGate, MidiNoteMode::PolyHocket, MidiNoteMode::PingVoices,
        };
        outConfig.midiNoteMode = (blob.midiNoteMode < kLegacyV1NoteModeMap.size())
                                     ? kLegacyV1NoteModeMap[blob.midiNoteMode]
                                     : MidiNoteMode::ChordGate;
    }
    outConfig.midiLpgDecayCc72 = (blob.midiLpgDecayPlus1 >= 1u && blob.midiLpgDecayPlus1 <= 128u)
                                     ? static_cast<uint8_t>(blob.midiLpgDecayPlus1 - 1u)
                                     : kDefaultMidiLpgDecayCc72;
    if (outInternalBpm != nullptr) {
        *outInternalBpm = (blob.internalBpmTenths == 0u)
                              ? kDefaultClockBpm
                              : clampf(static_cast<float>(blob.internalBpmTenths) * 0.1f,
                                       kMinInternalClockBpm, kMaxInternalClockBpm);
    }
    return true;
}

} // namespace ruido
