# Roadmap and ideas

Proposals for future work, published so the community can pick them up. Each
idea states its goal, the current state and the extension points it would use, a
feasibility analysis where one exists, and the acceptance criteria a
contribution has to meet. Implemented ideas stay here as a short record with a
pointer to the current documentation.

Contributions follow the same rules as the rest of the project: see
[developer.md](developer.md) for the layout and build, and
[design-notes.md](design-notes.md) for the invariants a change must respect.
Open an issue before a large change so the approach can be agreed first.

## Audio over the USART (implemented)

The host audio round-trip is implemented as an opt-in custom stream on the
telemetry UART, driven from the I2C extended page. See
[custom-audio-protocol.md](custom-audio-protocol.md) for the wire contract, the
capability discovery and the host bring-up sequence.

The implementation departs from the original sketch in this document:

- 24 kHz mono int16 in 64-sample frames, not 12 kHz; the host owns any rate
  conversion and the firmware only bridges its internal 24/48 kHz boundary.
- COBS framing that carries the whole telemetry packet split into equal chunks
  and interleaves the audio, with audio taking priority; frames are delimited by
  COBS and there is no per-frame length field.
- Four independent signals selected by a route mask (DEMOD, PLAY, MIC, TXIN)
  that the radio mode re-routes on receive and transmit, rather than a fixed
  insert mode.
- A small read-only capability block in the extended page reports the layout
  version, the stream capabilities, the sample rate and the frame size, so a
  host can discover support before opening the page.
