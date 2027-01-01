# Voice

Ownership: authority rules live in [`safety.md`](safety.md), hardware in
[`hardware.md`](hardware.md), pins in [`wiring.md`](wiring.md), numbers in
`robot.toml [audio]`, deployment facts in `mission.toml [audio]`. This file
defines where audio sits and what it may never do.

## 1. Boundary

Audio is perception and operator output. It cannot arm, disarm, raise a limit,
open a device or send a setpoint. The only arming authorities stay the console
`ARM` heartbeat and the RC transmitter; the mission service still only proposes
setpoints and the Pico still arbitrates every frame.

A future voice command is therefore one of two things:

- an **operator request** handled by the mission service (time, weather, music,
  calendar, language practice), which never reaches the motor path;
- a **motion proposal** inside an already-held operator lease, capped and
  expired like any other mission setpoint. A false positive must be harmless,
  and a voice "stop" may latch a stop but never start motion.

This is the A9 review in [`plan.md`](plan.md): no voice-driven movement before
that review closes.

## 2. Current slice

The mission computer owns a full-duplex I2S card carrying a mono microphone and
a mono amplifier; the mission service uses capture and single-source playback:

| Layer | Behaviour |
|---|---|
| Device | INMP441-class mono microphone and MAX98357A-class amplifier on the shared I2S clocks GPIO18/19, microphone on GPIO20, amplifier on GPIO21 with `SD_MODE` on GPIO16; ALSA card `xbotmic` |
| Capture | `audio.rs` spawns `arecord` (raw S16_LE mono), frames at 20 ms; a constant sample stream for 1 s marks the state `no_signal` (unplugged or dead I2S microphone) and rejects capture and noise-log requests until the stream varies again |
| Playback | `audio.rs` runs one playback source at a time while capture continues: `mpg123 -q -s` decodes an online radio URL to 44.1 kHz stereo PCM, `espeak-ng --stdout` synthesizes a saved phrase, and Rust applies the persisted software radio or speech volume before feeding raw PCM to `aplay` on `plughw:CARD=xbotmic,DEV=0`. The codec driver raises `SD_MODE` only while playback is active; starting a new source stops the old one |
| Meter | RMS in dBFS plus a VAD gate with hangover, published in `/api/audio` |
| Clips | `POST /api/audio/record` saves a bounded WAV; `GET /api/audio/clips` lists the library, `POST /api/audio/clips/:name/rename` sets a label, `POST /api/audio/clips/:name/delete` removes one, `GET /api/audio/clips/:name` downloads it |
| Noise log | `POST /api/audio/noise/start` writes one CSV row per second with a local timestamp and cuts event clips to `recordings/noise`; `GET /api/audio/noise` returns the live status, `GET /api/audio/noise/:name` downloads the CSV, `GET /api/audio/noise/:name/points` serves the downsampled timeline, `GET /api/audio/noise/list` lists saved logs, `POST /api/audio/noise/:name/rename` sets a label and `POST /api/audio/noise/:name/delete` removes a stopped log |
| Storage | `/var/lib/xbot/recordings`, pruned to `max_files` and `max_total_mb`; noise files have their own quota |
| Tuning | Settings card sliders set input gain and VAD threshold; defaults come from `robot.toml [audio] gain_db` and `vad_dbfs`, runtime values persist in `recordings/.audio-tuning.json` |
| Playback API | `POST /api/audio/volume` sets software radio volume 0-100, `POST /api/audio/speech-volume` sets software speech volume independently, `POST /api/audio/radio/play` starts a stored or supplied `http(s)` URL, `POST /api/audio/radio/stop` stops the active source, `POST /api/audio/phrases` adds a phrase, `POST /api/audio/phrases/:id/delete` removes it and `POST /api/audio/phrases/:id/speak` synthesizes and plays it; `/api/audio` carries the current playback state, active source and last playback error |
| Playback settings | Radio volume, speech volume, last radio URL and the phrase list (seeded with «Доброе утро», «Пора спать», «Привет») persist in `recordings/.audio-playback.json`; defaults come from `robot.toml [audio] playback_volume`, `speech_volume` and `speech_rate_wpm`, and `espeak-ng` picks the voice from the phrase script: Cyrillic text uses Ukrainian `uk`, other text uses English `en` |
| UI | Three Settings blocks: Microphone with level, speech flag, counters, gain/VAD controls, a record button and a saved-clip library with names, playback, download and delete; Speakers with independent radio and speech volume sliders that apply immediately, radio URL and play/stop controls, and a speech-phrase list with speak/delete/add controls; Noise log with session controls and a saved-noise-log library for chart view, names, download and delete |
| Failure | A missing device, unwritable directory or unplugged microphone is shown and retried; the robot keeps balancing |

The INMP441 has no ALSA volume control, so gain is software scaling of the
16-bit PCM with saturation, applied before the level meter, VAD, clips and
noise log. Raising it raises the room noise floor by the same number of
decibels; the VAD threshold is what decides which frames count as speech. The
MAX98357A card likewise exposes no playback mixer, so radio and speech have
independent quadratic software volume scales on playback PCM; a change is
heard on the next chunk.

### 2.1 Noise log

The noise log exists to answer "when did the room get loud" and to keep the
sound of that moment. It writes a CSV row per second with the UTC millisecond,
the local timestamp, elapsed time, RMS level, peak level, the VAD flag and the
name of the event clip that started during that second, if any. The card
starts a session for 1-12 hours, downloads the CSV and opens the newest clip.
The file lives under `recordings/noise`, is capped at 12 hours, and is pruned
with the oldest logs when the directory holds more than 16 sessions or 64 MB.

```text
unix_ms,time,elapsed_s,level_dbfs,peak_dbfs,speech,event
1797308405946,2026-12-14T20:20:05-08:00,1.200,-73.8,-69.4,0,
1797308425195,2026-12-14T20:20:25-08:00,20.449,-56.5,-44.9,1,event-1797308424195-0000.wav
```

Columns are located by header, so a log written before the local stamp still
loads and charts without it.

The card draws the session as a timeline that scrolls in time: RMS within a
band up to the crest of each bucket, the dBFS scale on the left, local clock
labels under the hours, and a red tick for every event clip. Clicking a tick
opens that clip. The page asks for a downsampled series, so a twelve-hour session
stays one small request rather than a megabyte of CSV.

An event clip is cut when the frame level stays 400 ms above the room baseline
plus `noise_event_margin_db` and above `noise_event_floor_dbfs`, both from
`robot.toml [audio]`. The baseline is a five-minute average, so the margin
follows a quiet bedroom and does not assume a fixed microphone gain. A clip is
10 s including 3 s from before the trigger, a 20 s cooldown turns one long
snoring episode into one file, and a session stops cutting after 96 clips. The
event files are pruned to the newest 128 files or 64 MB, separately from the
CSV quota.

It is deliberately not a snore detector. It locates the onset and shape of a
noisy period and keeps the sound for a human to confirm; deciding whether that
was snoring still needs a later classifier. Both the CSV and the clips live
under `/var/lib/xbot/recordings/noise` and can be removed with `rm`.

The card also lists saved noise logs newest first. Each row shows the optional
operator label, creation time, size and generated CSV name; the label is stored
in a `.label` sidecar beside the CSV, like clip names. View pins the chart to
that saved log (Live chart returns to the current session), Download fetches
the CSV, Save name sets or clears the label, and Delete removes a stopped log
and its sidecar. A log that is still recording must be stopped before it can
be deleted.

A service restart ends the session: the CSV keeps every row written before the
restart, but the page forgets the name because sessions live in memory. For a
long run, start the log after the last deploy of the day.

The microphone is on the Pi's 3V3 rail, so a long run needs the Pi awake for
the whole session. Powering the robot from its pack for hours drains the pack;
use a bench supply or a mains PSU with the drive stage off, and remember that
the microphone stops when the Pi stops.

## 3. What the requested assistant needs

The command list (time, alarm, weather, air quality, music, news, mail,
calendar, reminders, language practice) is a cognition workload, not a robot
control workload. It changes the architecture in four places.

### 3.1 Compute split

A Pi Zero 2 W has four 1 GHz A53 cores and 512 MB RAM, and the same board also
runs the web service, the LiDAR task and navigation. Speech recognition, speaker
identification, an LLM and TTS do not fit beside that with acceptable latency.

The robot stays a thin audio endpoint: capture, VAD, wake, playback. A cognition
host on the LAN (or a cloud endpoint when the operator opts in) runs STT,
diarisation, NLU, the skills and TTS. [`apps.md`](apps.md) already names this
layer "Cognition | Pi or external host".

### 3.2 Multi-speaker recognition

The INMP441 is one mono capsule. Single-channel speaker embeddings can separate
voices at close range, but far-field accuracy in a room with music and motor
noise is poor. Reliable "several people" needs an array for beamforming and
direction of arrival, plus enrolment clips per person.

The array is a later hardware change (2-4 capsules or a ReSpeaker-class HAT).
The capture layer must keep the source abstract so the mono path can be replaced
without touching the control service.

### 3.3 Playback and barge-in

The amplifier and speaker are fitted on `PCM_DOUT`/GPIO21 with `SD_MODE` on
GPIO16, sharing the microphone clocks on GPIO18/19. The `xbot-audio` overlay
exposes playback on the same `xbotmic` card, and a low-level `aplay` tone was
verified on 2026-12-24 with the codec driver logging amp enable and disable
around the stream. Capture continues at 16 kHz mono while playback runs. The
mission service now plays operator-requested online radio through `mpg123` and
saved speech phrases through `espeak-ng`, scaling PCM in software and piping it
to `aplay`; only one source plays at a time, and starting speech or radio
replaces the current source. Mixing music and speech, autonomous spoken
answers and echo cancellation remain future work.

With playback comes echo: the microphone hears the answer. Barge-in and music
need acoustic echo cancellation with the playback signal as the reference,
which is a host-side pipeline, not something the ALSA capture can do alone.

### 3.4 Skills and credentials

| Skill group | Needs | Where it runs |
|---|---|---|
| Time, alarm, reminders | Local clock, durable store | Cognition host |
| Calendar, mail | CalDAV/IMAP credentials, read-mostly, confirmation before writes | Cognition host |
| Weather, air quality | HTTP API; optional local sensor | Cognition host |
| Music, news | Local library or streaming account; RSS | Cognition host |
| Language practice | STT + LLM + TTS | Cognition host |

Keys and account tokens never go into `/var/lib/xbot` (`apps.md` forbids it) and
never into the repository. A calendar or mail write requires an explicit
confirmation step; a misheard "delete" is not recoverable.

## 4. Wake path

The Pico will later carry its own microphone so voice can wake the mission
computer while the Pi is off. That mic must be on a rail that survives the Pi
shutdown, and the Pico only raises a wake request: the same `W3` power handshake
still decides when the Pi rail comes up.

Two consequences are worth stating now:

- a cold boot is 15-25 s, so "robot, what time is it" cannot wait for it; either
  the Pi stays in a low-power listening state or the answer comes from the Pico
  or the cognition host without the Pi;
- the Pico microphone path is added after the Pi path is measured, and it never
  shares the balance loop.

## 5. Failure policy

| Failure | Result |
|---|---|
| Microphone absent or `arecord` missing | Card shows the error and retries; balance and mission control unaffected |
| Amplifier absent or speaker disconnected | Capture and mission control unaffected; playback runs silently or fails at ALSA and reports the error on the card |
| Radio decoder or speech synthesizer missing/failing | Playback returns to idle with the stderr or WAV error on the card; capture and mission control continue |
| Recordings directory unwritable | Capture continues for the meter; record requests return the storage error |
| Noise log unwritable or closed | The session stops with the error on the card; capture and control continue |
| Cognition host unreachable | Local time/alarm still work; no motion proposal is created |
| Low confidence or ambiguous speaker | Ask again; never guess a calendar write or a motion request |
| Mic hears a false "stop" | Harmless: stop is fail-safe |
| Mic hears a false motion command | Refused unless a real operator lease is already held |

## 6. Phases

| Phase | Deliverable | Gate |
|---|---|---|
| V1 | Pi capture, VAD, bounded clips, noise log, page card; full-duplex I2S card; operator radio and speech playback | this build; INMP441 and card `xbotmic` verified on the Pi 2026-12-14, MAX98357A playback card and SD_MODE gating verified 2026-12-24 |
| V2 | STT and intent on the cognition host, text answers on the page | no motor path |
| V3 | Wake word and autonomous spoken answers | speaker and AEC measured |
| V4 | Speaker enrolment and array | far-field accuracy recorded |
| V5 | Skills from the table above | credentials and confirmation policy agreed |
| V6 | Pico wake microphone | W3 power handshake and W4 policy |

Only V1 exists in the tree today. The rest stays in this document until its
gate closes; a stub that looks implemented is worse than a missing feature.
