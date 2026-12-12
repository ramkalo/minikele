# The host bridge: a synth page in a native shell

This synth is a web page that plays its engine. In a browser the engine is `engine.wasm` in an AudioWorklet
(`worklet.js`). In a **native shell**, an app or plugin that shows the same page in the platform's web view, the engine
is the export's C++ (`engine/`, `lemnos_engine.h`) compiled into the shell, and the page talks to it through the shell.
This file is the contract between the two: every export carries it, and a shell is built against it.

The page is unchanged: it finds out at run time which host it is in (the player's `nativeHost()`). The browser
protocol (`worklet.js`) and this one carry the same messages. Only the channel differs, and the shell adds a few
messages of its own.

## The channel

**Page → shell:** one message is one **JSON string**, posted to the shell's channel:

| Platform | Channel | The shell registers it as |
|---|---|---|
| Apple (WKWebView) | `webkit.messageHandlers.lemnosEngine.postMessage(json)` | a `WKScriptMessageHandler` named `lemnosEngine`; the body is a string |
| Android (WebView) | `lemnosEngine.postMessage(json)` | `addJavascriptInterface(bridge, "lemnosEngine")` with `@JavascriptInterface postMessage(String)` |

The page decides it is in a shell when one of those exists. Otherwise it is in a browser.

**Shell → page:** the shell calls `globalThis.lemnosHost.receive(message)` with a message object, or its JSON as a
string. On Apple that is `evaluateJavaScript`, on Android `evaluateJavascript`. The page installs `lemnosHost` while it
loads, so a shell should write `globalThis.lemnosHost?.receive(…)` and send nothing (or retry) before the page has
loaded. Calls come on the web view's main thread, in the order they are made.

## Page → shell

Units: a param's value is in its **manifest units**, the units of its range in `ready` (Hz, ms, 0…1…). A `param`,
`player` or `flight` is either its **index** (in `ready`'s order) or its **address**: `DSP###.<param>` for a param, a
player's address (`KFO.<DSP###>`, `KFO.<PAGE###.C###.K###>`, `SOLO.<handle>`), a Gap Flight's block address (`DSP###`).
An unknown address or an index out of range does nothing.

### The shell's own

| Message | What the shell does |
|---|---|
| `{ type: "setAudio", output, sampleRate, bufferSize }` | The player's audio preferences (the start screen's Preferences → Audio), sent before every `connect`: open the audio device with them. `output` is an output's `id` from `getAudio` (`""` the system default), `sampleRate` in Hz and `bufferSize` in frames (`0` for either: the device's own, or the lowest it gives). A value the device refuses falls back to its own. |
| `{ type: "connect" }` | Makes a fresh engine (the old one, if any, is gone: a page that connects again pushes every param, take and flight again), prepares it at the audio device's rate, and answers `ready` (or `error`). Audio does not run yet. |
| `{ type: "start" }` | Runs the engine's audio to the output. |
| `{ type: "stop" }` | Stops the audio; every note ends. The engine stays until the next `connect`. |

The page sends `setAudio` then `connect` when the player presses Start sound on the start menu, then `start` once it
has sent the params. A Menu button sends `stop`, and the next Start sends `setAudio` and `connect` again.

### The engine's (the same messages as the browser's)

| Message | C interface (`lemnos_engine.h`) |
|---|---|
| `{ type: "param", param, value }` | `lemnos_set_param` (an address goes through `lemnos_param_index`) |
| `{ type: "noteOn", note, velocity }` | `lemnos_note_on`; velocity 0…1 |
| `{ type: "noteOff", note }` | `lemnos_note_off` |
| `{ type: "allNotesOff" }` | `lemnos_all_notes_off` |
| `{ type: "bend", semitones }` | `lemnos_pitch_bend` |
| `{ type: "midi", bytes }` | `lemnos_midi`; `bytes` 1–3 numbers, one MIDI message |
| `{ type: "wheel", travel }` | `lemnos_wheel`; a mouse scroll in px, up positive |
| `{ type: "motion", player, slot, xy }` | `lemnos_set_motion`; slot 1…3, `xy` x, y pairs in 0…1, at most 1000 points (2000 numbers); fewer than two points empty the slot |
| `{ type: "sequence", flight, numbers }` | `lemnos_set_sequence`; a Gap Flight's flight, whole, at most 20483 numbers |
| `{ type: "flight", flight, flying, strike, height, across }` | `lemnos_flight`; `flying` true/false, `strike` 0…6 or −1, `height` and `across` 0…1 |

These are made for the audio thread: the shell queues them and applies them in order, between blocks.

### Asked: each carries an `id` and is answered with a `reply` of the same `id`

| Message | `value` of the reply |
|---|---|
| `{ type: "getState", id }` | every param as a JSON **string** (`lemnos_get_state`), `{"DSP001.cutoff": 1200, …}` |
| `{ type: "setState", id, state }` | how many params were set, or −1 if `state` is not JSON (`lemnos_set_state`); `state` is always a JSON string |
| `{ type: "scope", id, n }` | the last `n` (≤ 4096) output samples, mono, oldest first (`lemnos_scope`): **f32** |
| `{ type: "watch", id }` | one value per `watch` address (`lemnos_watch`): **f32** |
| `{ type: "spectrum", id, n, indices? }` | an array, one entry per `spectra` address, each the last `n` (≤ 4096) samples (`lemnos_spectrum`): **f32** each. With `indices`, only those entries need be copied; the others may be `null` |
| `{ type: "getAudio", id }` | what the Audio menu offers: `{ outputs: [{ id, name }], sampleRates, bufferSizes }`, the device's outputs (not the default, which the page always offers) and the rates (Hz) and buffer sizes (frames) it can open with. The page offers only the rates and sizes it knows (44100, 48000, 88200, 96000; 128 to 2048 frames). It is asked whenever the menu opens, with or without an engine; a shell that gives no reply within 2 s leaves the default output alone |
| `{ type: "voices", id, n, indices? }` | `{ active, scopes }`: `active` 16 values, 1 for each sounding voice slot (`lemnos_voice_active`): **f32**; `scopes` one entry per `voiceScopes` address, each an array of 16: the last `n` (≤ 2048) samples of that slot (`lemnos_voice_scope`) as **f32**, or `null` for a slot that is not sounding. With `indices`, only those entries need be copied; the others may be `null` |

The page asks for `watch` about 33 times a second while the sound is on, and for `spectrum` and `voices` as often but
only while a display that shows them is drawn, with `indices` naming those displays' addresses (an answer for every
address is still read right). The shell may answer
from a copy the audio thread made after its last block.

## Shell → page

| Message | When |
|---|---|
| `{ type: "ready", params, players, flights, watch, spectra, voiceScopes, sampleRate }` | answer to `connect`. `params` is every param `{ index, address, min, max, default }` in the engine's order (`lemnos_param_*`); `players` (`lemnos_motion_address`), `flights` (`lemnos_flight_address`), `watch` (`lemnos_watch_address`), `spectra` (`lemnos_spectrum_address`), `voiceScopes` (`lemnos_voice_scope_address`) are address lists in their order; `sampleRate` in Hz. |
| `{ type: "error", message }` | the engine could not be made: the page shows `message` and leaves the start menu up. |
| `{ type: "reply", id, value }` | the answer to an asked message. |
| `{ type: "sampleRate", value }` | the audio device changed rate and the engine was prepared again at it (the displays read it). |
| `{ type: "midi", bytes, input }` | one MIDI message from an input the shell listens to (Core MIDI, `android.media.midi`), as numbers, and the `id` of the input it came from (as `midiInputs` lists it). MIDI clock (0xF8) and Start, Continue and Stop (0xFA–0xFC) are messages of one byte. |
| `{ type: "midiInputs", inputs: [{ id, name }] }` | the MIDI inputs the shell listens to, whenever they change (and once as the page loads). The page's Preferences → MIDI switches each on or off by its `name`, and drops the messages of one that is off. |

**MIDI goes to the page only.** The page treats it as it treats Web MIDI's (`midi.js`): it plays the notes by sending
them back as `midi` messages (unless the start menu is up, MIDI-learn took the note, it is off the player's input
channel, or it is a pitch bend, mod wheel or aftertouch the player assigned to a control) and moves the controls
assigned to it. If the shell also played them, every note would sound twice.

### f32: arrays of floats

In a reply's `value`, an array of floats from the engine is an object `{ "f32": "<base64>" }`: the floats as 32-bit
IEEE little-endian, base64 encoded (RFC 4648, with padding). The page turns each into a `Float32Array`
(`engine-client.js`). JSON arrays of numbers would be several times larger, at 33 replies a second.

## Threads, as the shell must keep them

`lemnos_engine.h`: `lemnos_prepare` runs off the audio thread, everything else may run on it, except the state calls.
So a shell:
- queues the realtime messages without locking and allocating nothing on the audio thread, and drains the queue at the
  top of each audio block;
- answers `scope`, `watch`, `spectrum` and `voices` from what the audio thread copied out after a block (or directly
  when no audio runs);
- runs `getState` and `setState` off the audio thread, never while a block is being processed;
- makes and prepares the engine for `connect` (and for a new device rate) while no audio runs.

## Other things a shell gives the page

- **A real origin.** The page fetches `project.json`, `library.json`, `issues.json`, `block-info.md` and the
  handbook relative to itself, and loads ES modules. Serve the export folder from a custom scheme or an asset
  loader (Apple `WKURLSchemeHandler`, Android `WebViewAssetLoader`), never `file://`, with the right MIME types
  (`text/javascript` for `.js`).
- **Persistent storage.** The page keeps what the player changed in `localStorage` (`saved-state.js`): give the web view
  a persistent data store.
- **The page as shipped.** Bundle the export's page files. A shell needs none of `engine.wasm`, `worklet.js`,
  `engine/` (it compiles that) or `native/`.

In a shell the page never looks for a newer version of itself (the update notice): an app store updates the app.
