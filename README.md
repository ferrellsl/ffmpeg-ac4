# FFmpeg 9.1 with an AC-4 audio decoder

This branch is FFmpeg 9.1 with an **AC-4 audio decoder**: Dolby's audio format
used by ATSC 3.0 ("NextGen TV") broadcasts, some DVB services and streaming.
FFmpeg 9.1 can already find AC-4 in MPEG-TS, MP4 and raw `.ac4` files; what it
lacks is the decoder, and that is all this branch adds. The decoder,
`libavcodec/ac4dec.c`, is Paul B Mahol's (2019, LGPL 2.1 or later), extended
here.

FFmpeg's own README is [README-FFmpeg.md](README-FFmpeg.md).

## The patch

The second commit of this branch is the whole change: two new files and three
one-line edits. It applies to FFmpeg 9.1 and 9.0.3, alone or after Kodi's own
FFmpeg patches:

    git diff ffmpeg-9.1~2 ffmpeg-9.1~1

## What it decodes

- Mono, stereo, 5.0 and 5.1, including parametric surrounds (A-CPL) and the
  high-frequency extension (A-SPX), as ATSC 3.0 broadcasters send them.
- 5.1.4 and 7.1.4 channel-based immersive audio, rendered to 5.1 by default.
- Several presentations in one stream: the option `presentation` chooses one
  (0 is the first).

**Output sample rate.** AC-4 runs at an internal frame length tied to the video
frame rate. The decoder outputs that internal rate and leaves the resampling
to the caller: **46034 Hz** for 29.97 fps (ATSC 3.0), 46080 Hz for 30 fps,
51200 Hz for 25 fps. From the command line, add `-ar 48000`.

**Not supported**, and rejected with an error: object audio (A-JOC), IMS,
7.0/7.1 without height channels, 9.X.4, 22.2, the speech spectral frontend,
and the immersive codec modes SCPL, ASPX_SCPL and ASPX_ACPL_1. Codec mode
ASPX_ACPL_3 gives the front channels only.

Options: `presentation`, `aspx_5x` (A-SPX in 5.x, on by default),
`immersive_output` (`5.1` by default, `7.1`, or `top` for all the decoded
channels) and `companding` (codec mode ASPX_AJCC).

## Since the FFmpeg 6.0.1 version

- Counts and positions read from the stream are checked before they are used.
  Damaged streams could crash the earlier versions.
- A stereo pair that shares its A-SPX framing now shares all of it.
- Slightly more accurate treble in 5.1: two arrays were too small for the
  number of subbands that broadcasts use.
- 7.0/7.1 and IMS streams, which were only partly parsed, are rejected instead
  of played as noise.

## How it was checked

- Against Dolby's decode of the same program, from the AC-4 Online Delivery
  Kit 1.5.
- Against the FFmpeg 6.0.1 version, with Dolby's test streams and an ATSC 3.0
  recording.
- With GCC, Clang and Visual Studio 2022.
- By fuzzing, with AddressSanitizer and UndefinedBehaviorSanitizer.

## Support

This is shared as-is, and isn't an official FFmpeg or Kodi release: please
don't report problems with it to either project. Problems with AC-4 decoding
itself are welcome as
[GitHub issues](https://github.com/ferrellsl/ffmpeg-ac4/issues): say what the
stream is, and attach a short sample if you can.
