# FFmpeg with an AC-4 audio decoder

FFmpeg with an **AC-4 audio decoder**: Dolby's audio format used by ATSC 3.0
("NextGen TV") broadcasts, some DVB services and streaming. FFmpeg itself can
find AC-4 in a file or broadcast, but can't decode it yet.

## Which version to use

| Branch | FFmpeg | For |
|---|---|---|
| [`ffmpeg-9.1`](https://github.com/ferrellsl/ffmpeg-ac4/tree/ffmpeg-9.1) | 9.1 | **Most people.** The current decoder on a release of FFmpeg |
| [`ac4-upstream`](https://github.com/ferrellsl/ffmpeg-ac4/tree/ac4-upstream) | development version, December 27, 2026 | The current decoder on FFmpeg master, the same code as the pull request |
| [`ffmpeg-6.0.1`](https://github.com/ferrellsl/ffmpeg-ac4/tree/ffmpeg-6.0.1) | 6.0.1 | An older decoder, for players based on Kodi 21.3 |
| `master` (this one) | 4.3 | The first version, kept for its history |

New work goes into `ffmpeg-9.1` and `ac4-upstream`. The older branches don't
have its fixes, among them fixes for crashes on damaged streams.

    git clone --depth 1 -b ffmpeg-9.1 https://github.com/ferrellsl/ffmpeg-ac4.git
    cd ffmpeg-ac4
    ./configure
    make

The decoder is on by default and needs no extra libraries.

## What the current version decodes

- Mono, stereo and 5.1, including parametric surrounds (A-CPL) and the
  high-frequency extension (A-SPX), as ATSC 3.0 broadcasters send them.
- 5.1.4 and 7.1.4 channel-based immersive audio, with all its channels or
  downmixed to 5.1 or 7.1.
- Immersive stereo (IMS), decoded as stereo.
- Several presentations (such as languages) in one stream.

The output is 48 kHz (or 44.1 kHz for streams coded at that rate). Object audio
(A-JOC) and a few less common modes are not supported; the
[`ffmpeg-9.1`](https://github.com/ferrellsl/ffmpeg-ac4/tree/ffmpeg-9.1) README
has the list, the decoder's options, and how it was checked.

## Where it comes from

The decoder, `libavcodec/ac4dec.c`, was written by Paul B Mahol (2019, LGPL 2.1
or later) and is extended here. The current version also has two fixes by
Michael Niedermayer. It has been submitted to FFmpeg as pull request
[#26821](https://code.ffmpeg.org/FFmpeg/FFmpeg/pulls/26821).

## Players that use it

- [Direct Tuner TV](https://github.com/ferrellsl/kodi-ac4), based on Kodi 21.3,
  for Windows, Linux and Android. The `ffmpeg-6.0.1` branch goes with it.
- [inputstream.ac4](https://github.com/ferrellsl/inputstream.ac4), an add-on
  for standard Kodi (early test version).

## Support

This is shared as-is, for anyone it's useful to. I can't help with building
FFmpeg, or with installing or configuring Kodi, PVR back ends (such as
NextPVR), tuners, skins or add-ons: for those, please use the
[Kodi forum](https://forum.kodi.tv/) or the
[NextPVR forum](https://forums.nextpvr.com/). This isn't an official FFmpeg
or Kodi release, so please don't report problems with it to either project.

Problems with **AC-4 decoding itself** (no sound, wrong channels, distortion
on a stream that plays fine elsewhere) are welcome as
[GitHub issues](https://github.com/ferrellsl/ffmpeg-ac4/issues): say what the
stream is, and attach a short sample if you can.

## The first version: FFmpeg 4.3 (this branch)

This branch is FFmpeg 4.3 (a development snapshot from early 2021) with the
decoder. Everything below is about this old version only.

### What it decodes

- Mono, stereo and 5.1 AC-4 (the forms broadcasters mostly use), and 7.1.
- 5.1 with parametric surrounds (A-CPL) and the high-frequency extension
  (A-SPX), as ATSC 3.0 broadcasters send it.
- Several presentations in one stream: the decoder option `-presentation N`
  chooses one (0 is the first).

**Output sample rate.** AC-4 runs at an internal frame length tied to the
video frame rate, and the specification has the decoder resample it to the
external rate. This decoder outputs the internal rate and leaves the
resampling to the caller (FFmpeg's resampler, or Kodi's): **46034 Hz** for
29.97 fps (ATSC 3.0), 46080 Hz for 30 fps, 51200 Hz for 25 fps, 48000 Hz where
no resampling is needed. To get 48 kHz from the command line, add
`-ar 48000`.

### How it was checked

Against Dolby's own decode of the same program: the AC-4 Online Delivery
Kit 1.5 from Dolby carries the same material as AC-4 5.1 and as Dolby Digital
Plus 5.1 (decoded by FFmpeg's E-AC-3 decoder). Correlation of the decoded
waveforms below 4 kHz: center 1.00, LFE 0.96, front left/right 0.92/0.91,
the A-CPL surrounds 0.70/0.64; the channel levels agree within about half a
dB of each other (all about 4 dB below the DD+ track: its loudness
normalization differs). The kit's channel-identification signal decodes
with every channel within 1-2 dB of the DD+ version, second by second, and
its 29.97 fps version lasts as long as the reference.

### Known limitations

- **A-CPL is done for 5.x codec modes ASPX_ACPL_1 and ASPX_ACPL_2** (those
  found in ATSC 3.0 broadcasts and Dolby's test material). ASPX_ACPL_3 and
  A-CPL in 7.x elements are not done yet: no test material uses them so far.
- **Immersive AC-4 (IMS, A-JOC / Atmos, and 5.1.4 and other channel
  configurations with height channels) is not supported here**: such frames
  are rejected with an error. 5.1.4 is decoded on the `ffmpeg-6.0.1` branch.

### Changes in this repository

- **Parametric surrounds (A-CPL) for 5.x.** Much 5.1 on ATSC 3.0 is sent as
  left, right, center and LFE, the surrounds described by parameters for the
  decoder to rebuild. The parameters were parsed but never used, so the
  surrounds were silent - and the fronts came out about 6 dB too quiet, since
  what is sent for them is a scaled mix of front and surround. Now done as in
  ETSI TS 103 190-1 V1.4.1 clause 5.7.7: differential decoding and
  dequantization of the alpha and beta parameters, the decorrelators and
  transient ducker, and the A-CPL modules in the QMF domain.
- **High frequencies (A-SPX) for 5.x.** A-SPX was applied to mono and stereo
  only, so 5.1 stopped at the core coder's bandwidth (about 14 kHz). The
  stereo and mono A-SPX processing now serves 5.x channels too, before A-CPL.
  (Decoder option `aspx_5x` turns it off, for comparison.)
- **A-SPX gains.** The band above the A-SPX crossover came out too low and too
  noisy, most of all for speech in the center channel. Fixed from TS 103 190-1
  clause 5.7.6: Huffman offsets of the first envelope value, noise floor
  deltas, the envelope estimate, the 16-bit working scale, the time alignment
  of Q_high, the limiter groups, time deltas across frequency resolution and
  step size changes, and alpha coefficients (which overflowed float).
- **Sample rate (speed and pitch).** The decoder output each frame at 48 kHz
  without the resampling the specification requires (TS 103 190-1 4.3.3.2.6,
  6.2.15): ATSC 3.0 audio (29.97 fps) played 4 % fast and 0.7 semitone sharp,
  25 fps material 6.7 % slow. It now reports the internal rate (see "Output
  sample rate" above).
- **Polarity.** Every channel came out inverted against Dolby's decode; the
  output is now the right way up.
- **Channel order (the LFE).** The decoder put the LFE after the main
  channels, where FFmpeg's 5.1 and 7.1 layouts expect it fourth
  (front left, front right, center, LFE, ...). In 5.1 the subwoofer got the
  left surround and the LFE came out of the right surround speaker. The
  output is now reordered to FFmpeg's layouts (see the end of
  `ac4_decode_frame` in `libavcodec/ac4dec.c`). Checked against 5.1 AC-4
  recorded from ATSC 3.0 broadcasts: the LFE is now output channel 4.
- **Immersive streams no longer crash the decoder.** In immersive (IMS)
  streams, channels could reach the spectrum reordering with window offsets
  left over from an earlier frame, and the decoder wrote far past its buffers
  (a segfault, which in Kodi closes the player). Each channel's window layout
  is now checked against the buffers first (`channel_windows_valid()`), and a
  frame that doesn't fit is rejected as invalid data.
- **No phantom AC-4 track from subtitles.** An MPEG-TS private stream that
  isn't otherwise identified is assumed to be AC-4, which also caught the
  STPP (TTML subtitle) stream of ATSC 3.0 broadcasts and listed it as a
  0-channel AC-4 track. A registration descriptor now decides: `AC-4` marks
  AC-4, anything else (such as `STPP`) leaves the stream as data.
- **Out-of-bounds reads and writes in window grouping.** The LFE channel looked
  up its window-grouping bit count with a transform index of 4, past the end
  of the tables; it is one long window, so it now uses none. The
  scale-factor grouping array also had room for one entry fewer than the
  decoder can write.
- **Building with current compilers.** `libavcodec/x86/mathops.h` has
  FFmpeg's later fix for inline assembly that newer assemblers reject
  ("operand type mismatch for `shr`"), so the tree builds with today's
  MSYS2/MinGW-w64 GCC.

### Building

As any FFmpeg of its time: `./configure` (for example
`--enable-shared --disable-static`), then `make`. It has been built with
MSYS2/MinGW-w64 and with Visual Studio 2019 (`--toolchain=msvc`).

---

FFmpeg README
=============

FFmpeg is a collection of libraries and tools to process multimedia content
such as audio, video, subtitles and related metadata.

## Libraries

* `libavcodec` provides implementation of a wider range of codecs.
* `libavformat` implements streaming protocols, container formats and basic I/O access.
* `libavutil` includes hashers, decompressors and miscellaneous utility functions.
* `libavfilter` provides a mean to alter decoded Audio and Video through chain of filters.
* `libavdevice` provides an abstraction to access capture and playback devices.
* `libswresample` implements audio mixing and resampling routines.
* `libswscale` implements color conversion and scaling routines.

## Tools

* [ffmpeg](https://ffmpeg.org/ffmpeg.html) is a command line toolbox to
  manipulate, convert and stream multimedia content.
* [ffplay](https://ffmpeg.org/ffplay.html) is a minimalistic multimedia player.
* [ffprobe](https://ffmpeg.org/ffprobe.html) is a simple analysis tool to inspect
  multimedia content.
* Additional small tools such as `aviocat`, `ismindex` and `qt-faststart`.

## Documentation

The offline documentation is available in the **doc/** directory.

The online documentation is available in the main [website](https://ffmpeg.org)
and in the [wiki](https://trac.ffmpeg.org).

### Examples

Coding examples are available in the **doc/examples** directory.

## License

FFmpeg codebase is mainly LGPL-licensed with optional components licensed under
GPL. Please refer to the LICENSE file for detailed information.

## Contributing

Patches should be submitted to the ffmpeg-devel mailing list using
`git format-patch` or `git send-email`. Github pull requests should be
avoided because they are not part of our review process and will be ignored.
