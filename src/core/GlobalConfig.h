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

// External MIDI continuous CC takeover behavior in GLOBAL CONFIG.
enum class MidiCcMode : uint8_t {
    Pickup = 0, // Default: soft-takeover catches smoothly when crossing live value
    Jump = 1,   // Optional: immediate jump to incoming CC value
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

// Canonical Ruido firmware release version string (`src/core/Version.h`).
inline constexpr char kRuidoVersionStr[] = RUIDO_VERSION_STR;

// Active sub-screen inside the right-panel GLO `GLOBAL CONFIG` overlay.
inline constexpr uint8_t kFactoryResetConfirmTicks = 24u; // 6 CW detents (24 X4 quadrature ticks)

enum class ConfigSubView : uint8_t {
    List = 0,
    FactoryResetConfirm = 1,
    CleanInitConfirm = 2,
    FactoryResetDone = 3,
    CleanInitDone = 4,
    Credits = 5,
    Midi = 6,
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

// Top-level descriptor IDs for the right-panel GLO `GLOBAL CONFIG` list menu (7 rows, with all
// external MIDI settings consolidated into the `MIDI` submenu).
enum class ConfigItemId : uint8_t {
    OutputRouting = 0,
    PressureTouch = 1,
    MuteMode = 2,
    SnapMode = 3,
    Midi = 4,
    FactoryReset = 5,
    Credits = 6,
    Count = 7
};

inline constexpr size_t kNumGlobalConfigItems = static_cast<size_t>(ConfigItemId::Count);
inline constexpr uint8_t kDefaultMidiKeybedChannel = 16u;

constexpr bool isGlobalConfigActionItem(ConfigItemId id) noexcept {
    return id == ConfigItemId::Midi || id == ConfigItemId::FactoryReset ||
           id == ConfigItemId::Credits;
}

// Descriptor IDs for the `GLOBAL CONFIG -> MIDI` (`MIDI CONFIG`) submenu.
enum class MidiConfigItemId : uint8_t {
    MainChannel = 0,
    MacroChannel = 1,
    ClockSync = 2,
    MidiTransport = 3,
    MidiCcMode = 4,
    MidiOut = 5,
    Count = 6
};

inline constexpr size_t kNumMidiConfigItems = static_cast<size_t>(MidiConfigItemId::Count);

inline constexpr std::array<const char*, 17> kMidiChannelLabels = {
    "OMNI", "CH 1",  "CH 2",  "CH 3",  "CH 4",  "CH 5",  "CH 6",  "CH 7",  "CH 8",
    "CH 9", "CH 10", "CH 11", "CH 12", "CH 13", "CH 14", "CH 15", "CH 16",
};

inline constexpr std::array<const char*, 17> kMidiKeybedChannelLabels = {
    "OFF",  "CH 1",  "CH 2",  "CH 3",  "CH 4",  "CH 5",  "CH 6",  "CH 7",  "CH 8",
    "CH 9", "CH 10", "CH 11", "CH 12", "CH 13", "CH 14", "CH 15", "CH 16",
};

struct GlobalConfigState {
    KeySwitchMode muteMode = KeySwitchMode::Latching;
    KeySwitchMode snapMode = KeySwitchMode::Latching;
    ClockSyncMode clockSync = ClockSyncMode::Auto;
    MidiTransportMode midiTransport = MidiTransportMode::Off;
    uint8_t midiChannel = 0u;                              // 0 = OMNI, 1..16 = MIDI Channel 1..16
    uint8_t midiKeybedChannel = kDefaultMidiKeybedChannel; // 0 = OFF, 1..16 = CH 1..16
    MidiCcMode midiCcMode = MidiCcMode::Pickup;            // Default: clickless soft-takeover
    bool midiOutEnabled = false;                           // Default: OFF (no unsolicited MIDI Out)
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

// Returns true when a MIDI Channel Voice status byte (`0x80..0xEF`) lands on `midiKeybedChannel`
// (`1..16`; returns false when `0 = OFF`).
constexpr bool isMidiKeybedChannel(uint8_t configuredKeybedChannel, uint8_t statusByte) noexcept {
    if (configuredKeybedChannel == 0u || configuredKeybedChannel > 16u || statusByte < 0x80u ||
        statusByte >= 0xF0u) {
        return false;
    }
    return static_cast<uint8_t>((statusByte & 0x0Fu) + 1u) == configuredKeybedChannel;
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
    case ConfigItemId::Midi:
        return "MIDI";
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
        return 1;
    case ConfigItemId::PressureTouch:
        return static_cast<int32_t>(kNumPressureTouchLevels) - 1;
    case ConfigItemId::Midi:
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
    case ConfigItemId::Midi:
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
    case ConfigItemId::Midi:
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
    case ConfigItemId::Midi:
        return "CONFIG >";
    case ConfigItemId::FactoryReset:
        return "RESET >";
    case ConfigItemId::Credits:
        return "v" RUIDO_VERSION_STR " >";
    case ConfigItemId::Count:
        break;
    }
    return "";
}

constexpr const char* midiConfigItemLabel(MidiConfigItemId id) noexcept {
    switch (id) {
    case MidiConfigItemId::MainChannel:
        return "Main Channel";
    case MidiConfigItemId::MacroChannel:
        return "Macro Channel";
    case MidiConfigItemId::ClockSync:
        return "Clock In";
    case MidiConfigItemId::MidiTransport:
        return "Run/Stop";
    case MidiConfigItemId::MidiCcMode:
        return "CC Mode";
    case MidiConfigItemId::MidiOut:
        return "MIDI Out";
    case MidiConfigItemId::Count:
        break;
    }
    return "";
}

constexpr int32_t midiConfigMaxIndex(MidiConfigItemId id) noexcept {
    switch (id) {
    case MidiConfigItemId::MainChannel:
    case MidiConfigItemId::MacroChannel:
        return 16;
    case MidiConfigItemId::ClockSync:
    case MidiConfigItemId::MidiCcMode:
    case MidiConfigItemId::MidiOut:
        return 1;
    case MidiConfigItemId::MidiTransport:
        return 2;
    case MidiConfigItemId::Count:
        break;
    }
    return 0;
}

constexpr int32_t midiConfigGetIndex(MidiConfigItemId id,
                                     const GlobalConfigState& config) noexcept {
    switch (id) {
    case MidiConfigItemId::MainChannel:
        return static_cast<int32_t>((config.midiChannel <= 16u) ? config.midiChannel : 0u);
    case MidiConfigItemId::MacroChannel:
        return static_cast<int32_t>((config.midiKeybedChannel <= 16u) ? config.midiKeybedChannel
                                                                      : kDefaultMidiKeybedChannel);
    case MidiConfigItemId::ClockSync:
        return (config.clockSync == ClockSyncMode::Internal) ? 0 : 1;
    case MidiConfigItemId::MidiTransport:
        return static_cast<int32_t>(config.midiTransport);
    case MidiConfigItemId::MidiCcMode:
        return (config.midiCcMode == MidiCcMode::Jump) ? 1 : 0;
    case MidiConfigItemId::MidiOut:
        return config.midiOutEnabled ? 1 : 0;
    case MidiConfigItemId::Count:
        break;
    }
    return 0;
}

inline bool midiConfigSetIndex(MidiConfigItemId id, int32_t idx,
                               GlobalConfigState& config) noexcept {
    switch (id) {
    case MidiConfigItemId::MainChannel: {
        const auto next = static_cast<uint8_t>((idx <= 0) ? 0 : ((idx > 16) ? 16 : idx));
        const bool changed = (config.midiChannel != next);
        config.midiChannel = next;
        return changed;
    }
    case MidiConfigItemId::MacroChannel: {
        const auto next = static_cast<uint8_t>((idx <= 0) ? 0 : ((idx > 16) ? 16 : idx));
        const bool changed = (config.midiKeybedChannel != next);
        config.midiKeybedChannel = next;
        return changed;
    }
    case MidiConfigItemId::ClockSync: {
        const ClockSyncMode next = (idx > 0) ? ClockSyncMode::Auto : ClockSyncMode::Internal;
        const bool changed = (config.clockSync != next);
        config.clockSync = next;
        return changed;
    }
    case MidiConfigItemId::MidiTransport: {
        const MidiTransportMode next = (idx <= 0)   ? MidiTransportMode::Off
                                       : (idx == 1) ? MidiTransportMode::PhaseOnly
                                                    : MidiTransportMode::RunStop;
        const bool changed = (config.midiTransport != next);
        config.midiTransport = next;
        return changed;
    }
    case MidiConfigItemId::MidiCcMode: {
        const MidiCcMode next = (idx > 0) ? MidiCcMode::Jump : MidiCcMode::Pickup;
        const bool changed = (config.midiCcMode != next);
        config.midiCcMode = next;
        return changed;
    }
    case MidiConfigItemId::MidiOut: {
        const bool next = (idx > 0);
        const bool changed = (config.midiOutEnabled != next);
        config.midiOutEnabled = next;
        return changed;
    }
    case MidiConfigItemId::Count:
        break;
    }
    return false;
}

constexpr const char* midiConfigValueLabel(MidiConfigItemId id,
                                           const GlobalConfigState& config) noexcept {
    switch (id) {
    case MidiConfigItemId::MainChannel: {
        const uint8_t ch = (config.midiChannel <= 16u) ? config.midiChannel : 0u;
        return kMidiChannelLabels[ch];
    }
    case MidiConfigItemId::MacroChannel: {
        const uint8_t ch = (config.midiKeybedChannel <= 16u) ? config.midiKeybedChannel
                                                             : kDefaultMidiKeybedChannel;
        return kMidiKeybedChannelLabels[ch];
    }
    case MidiConfigItemId::ClockSync:
        return (config.clockSync == ClockSyncMode::Internal) ? "OFF" : "AUTO";
    case MidiConfigItemId::MidiTransport:
        return midiTransportShortLabel(config.midiTransport);
    case MidiConfigItemId::MidiCcMode:
        return (config.midiCcMode == MidiCcMode::Jump) ? "JUMP" : "PICKUP";
    case MidiConfigItemId::MidiOut:
        return config.midiOutEnabled ? "ON" : "OFF";
    case MidiConfigItemId::Count:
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
    const uint8_t kbCh =
        (config.midiKeybedChannel <= 16u) ? config.midiKeybedChannel : kDefaultMidiKeybedChannel;
    const uint8_t kbEnc = static_cast<uint8_t>((kbCh + 1u) & 0x1Fu); // 1 = OFF, 2..17 = CH 1..16
    const uint8_t jumpBit = (config.midiCcMode == MidiCcMode::Jump) ? 0x80u : 0x00u;
    blob.activeSnapshotSlot = static_cast<uint8_t>((activeSlot & 3u) | (kbEnc << 2u) | jumpBit);
    const auto rawModel = static_cast<uint8_t>(model);
    const uint8_t modelBits =
        (rawModel < static_cast<uint8_t>(KeyboardModel::Count)) ? rawModel : 0u;
    const uint8_t midiOutBits = 0x10u | (config.midiOutEnabled ? 0x04u : 0x00u);
    blob.keyboardModel = static_cast<uint8_t>((modelBits & 3u) | midiOutBits);
    uint8_t flags = 0u;
    if (global.monoCollapse) {
        flags |= (1u << 0u);
    }
    // Bit 1 (1u << 1u) reserved as 0 (retired pitchPressureMode).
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
    const uint8_t kbEnc = static_cast<uint8_t>((blob.activeSnapshotSlot >> 2u) & 0x1Fu);
    outConfig.midiKeybedChannel = (kbEnc >= 1u && kbEnc <= 17u) ? static_cast<uint8_t>(kbEnc - 1u)
                                                                : kDefaultMidiKeybedChannel;
    outConfig.midiCcMode =
        ((blob.activeSnapshotSlot & 0x80u) != 0u) ? MidiCcMode::Jump : MidiCcMode::Pickup;
    const uint8_t rawModelBits = static_cast<uint8_t>(blob.keyboardModel & 3u);
    outModel = (rawModelBits < static_cast<uint8_t>(KeyboardModel::Count))
                   ? static_cast<KeyboardModel>(rawModelBits)
                   : KeyboardModel::LiveMixer;
    outConfig.midiOutEnabled = ((blob.keyboardModel & 0x14u) == 0x14u);
    inOutGlobal.monoCollapse = (blob.configFlags & (1u << 0u)) != 0u;
    // Bit 1 (1u << 1u) ignored on load so legacy flash settings never lock pitch-pressure mode.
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
