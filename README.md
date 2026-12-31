# Ruido

4-oscillator drone and noise instrument firmware for the **M-VAVE FM-1** (`FM-1_312`), with overdrive, dual resonant filters, 8 LFOs, scene morphing, pressure-sensitive keybed effects, a pressure looper, a random patch generator, and external MIDI control. Built as a dry stereo source for live performance, FX pedals, and modular rigs, with analog TRS and USB-C audio.

**Install Firmware:** [thefirmwarehub.com/firmware/ruido](https://thefirmwarehub.com/firmware/ruido/)

## Documentation

- [User Guide](https://noisexrecords.com/ruido)
- [Changelog](CHANGELOG.md)
- [Roadmap](docs/ROADMAP.md)
- [Technical Architecture](docs/ARCHITECTURE.md)
- [External MIDI Map](docs/MIDI_CONTROLLERS.md)
- [MIDI Controller Templates](docs/assets/midi/README.md)

## Simulator & Tests

```bash
make test    # Run DSP, UI, macOS, and Wasm tests
make serve   # Start browser simulator at http://127.0.0.1:8080
```

## Building & Flashing from Source

```bash
make fm1-image   # Build Docker toolchain + emulator image (one-time)
make fm1-check   # Compile build/fm1/ruido.fwsc and run hardware emulator checks
make fm1-info    # Check USB-MIDI connection
make fm1-flash   # Flash firmware over USB-MIDI
```

Hold `OCT-` while powering on the FM-1 to enter USB rescue mode if an update is interrupted.

## License

`GPL-3.0-only`. See [LICENSE](LICENSE) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
