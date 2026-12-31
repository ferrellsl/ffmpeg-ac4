# FFmpeg 9.1 with an AC-4 audio decoder

This branch is FFmpeg 9.1 with an **AC-4 audio decoder**: Dolby's audio format
used by ATSC 3.0 ("NextGen TV") broadcasts, some DVB services and streaming.
FFmpeg 9.1 can already find AC-4 in MPEG-TS, MP4 and raw `.ac4` files; what it
lacks is the decoder, and that is all this branch adds. The decoder,
`libavcodec/ac4dec.c`, is Paul B Mahol's (2019, LGPL 2.1 or later), extended
here.

FFmpeg's own README is [README-FFmpeg.md](README-FFmpeg.md).

## The patch

This branch carries the decoder from FFmpeg pull request
[#26821](https://code.ffmpeg.org/FFmpeg/FFmpeg/pulls/26821), as of December 28,
2026, on FFmpeg 9.1. It includes two fixes by Michael Niedermayer. The decoder
source is the same file as in the pull request. The same code on FFmpeg master
is the [ac4-upstream](https://github.com/ferrellsl/ffmpeg-ac4/tree/ac4-upstream)
branch. The whole change against FFmpeg 9.1, without the README files:

    git diff 76353be HEAD -- libavcodec doc tests

## Getting and building it

    git clone --depth 1 -b ffmpeg-9.1 https://github.com/ferrellsl/ffmpeg-ac4.git
    cd ffmpeg-ac4
    ./configure
    make

The decoder is on by default and needs no extra libraries. To check it:

    ./ffmpeg -decoders | grep ac4

## What it decodes

- Mono to 7.1.4: stereo, 5.1, 5.1.4 and 7.1.4 channel-based immersive audio,
  including parametric surrounds (A-CPL) and the high-frequency extension
  (A-SPX), as ATSC 3.0 broadcasters send them.
- Immersive stereo (IMS), decoded as stereo.
- Several presentations in one stream.

**Output.** 48 kHz (or 44.1 kHz for streams coded at that rate). At frame rates
where AC-4 runs at another internal rate, such as 29.97 fps (ATSC 3.0) and
25 fps, the decoder resamples to 48 kHz itself; at 29.97 fps frames have 1601
or 1602 samples. The latency of the decoder is left out at the start and
given at the end of the stream, so the audio lines up with the timestamps.
Lost frames leave a gap of their length in the timestamps, with the audio up to
it kept; after more than four, decoding starts again at the next I-frame.

**Options.** `presentation` selects a presentation by its `presentation_id`
(or by index if the stream has none; the default picks the first one that can
be decoded). `downmix` set to `5.1` or `7.1` downmixes immersive audio; by
default it is decoded with all its channels.

**Not supported**, and rejected with an error: object audio (A-JOC), 7.x
without height channels, A-CPL modes 1 and 3, the speech spectral frontend,
presentations with separate dialogue, and frames split over several
substreams or frames.

**MPEG-TS.** FFmpeg 9.1 has no AC-4 parser; FFmpeg master has one since
October 2026. Streams whose PES packets hold whole AC-4 frames, as broadcasts
normally send them, decode fine; streams that split frames across PES packets
need the parser.

## How it was checked

- The AC-4 tests of the pull request (`make fate-ac4`, with FFmpeg's sample
  suite), on FFmpeg 9.1 as well as on master, and full decodes of our test
  streams, which match on both.
- Against Dolby's decode of the same program, from the AC-4 Online Delivery
  Kit 1.5, and against the E-AC-3 version of Dolby's Audio ID content.
- By fuzzing, with AddressSanitizer and UndefinedBehaviorSanitizer.

## Support

This is shared as-is, and isn't an official FFmpeg or Kodi release: please
don't report problems with it to either project. Problems with AC-4 decoding
itself are welcome as
[GitHub issues](https://github.com/ferrellsl/ffmpeg-ac4/issues): say what the
stream is, and attach a short sample if you can.
