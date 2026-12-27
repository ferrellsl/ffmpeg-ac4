FATE_AC4-$(call PCM, AC4, AC4, ARESAMPLE_FILTER) += fate-ac4-2ch
fate-ac4-2ch: CMD = pcm -i $(TARGET_SAMPLES)/ac4/audio_id_2ch_2997fps.ac4 -frames:a 30
fate-ac4-2ch: REF = $(SAMPLES)/ac4/audio_id_2ch_2997fps_2.pcm

# Two stereo tracks in five presentations: EMDF data only, then with presentation_id
# 3 the second track with the unknown version 3, 2 7.1 (not supported), 1 the first
# track and 0 the second track. From frame 6 on the last two change places. The
# default is the first one that can be decoded, and stays the same presentation.
FATE_AC4-$(call PCM, AC4, AC4, ARESAMPLE_FILTER) += fate-ac4-presentation-default
fate-ac4-presentation-default: CMD = pcm -i $(TARGET_SAMPLES)/ac4/presentations.ac4 -frames:a 30
fate-ac4-presentation-default: REF = $(SAMPLES)/ac4/audio_id_2ch_2997fps_2.pcm

# The second track, presentation_id 0, with one lost frame, which is concealed,
# then 20, after which decoding starts again at the I-frame 30, without the latency
# of the decoder, as at the start.
FATE_AC4-$(call PCM, AC4, AC4, NOISE_BSF ARESAMPLE_FILTER) += fate-ac4-presentation-id-loss
fate-ac4-presentation-id-loss: CMD = pcm -presentation 0 -bsf:a "noise=drop=eq(n\,4)+between(n\,10\,29)" -i $(TARGET_SAMPLES)/ac4/presentations.ac4
fate-ac4-presentation-id-loss: REF = $(SAMPLES)/ac4/presentations_loss_2.pcm

FATE_AC4-$(call PCM, MOV, AC4, ARESAMPLE_FILTER) += fate-ac4-514ch
fate-ac4-514ch: CMD = pcm -i $(TARGET_SAMPLES)/ac4/audio_id_514ch_25fps.mp4 -frames:a 15
fate-ac4-514ch: REF = $(SAMPLES)/ac4/audio_id_514ch_25fps_2.pcm

FATE_AC4-$(call PCM, MOV, AC4, ARESAMPLE_FILTER) += fate-ac4-514ch-downmix
fate-ac4-514ch-downmix: CMD = pcm -downmix 5.1 -i $(TARGET_SAMPLES)/ac4/audio_id_514ch_25fps.mp4 -frames:a 15
fate-ac4-514ch-downmix: REF = $(SAMPLES)/ac4/audio_id_514ch_25fps_downmix_2.pcm

# The decoder works in floating point, so compare against reference PCM
# instead of checksums.
$(FATE_AC4-yes): CMP  = oneoff
$(FATE_AC4-yes): FUZZ = 2

FATE_SAMPLES_FFMPEG += $(FATE_AC4-yes)
fate-ac4: $(FATE_AC4-yes)

# Immersive stereo: a stereo substream in a presentation that signals 7.1. At 25 fps the
# frames of 2048 samples are resampled to 1920 at 48 kHz. The output leaves out as many
# samples at the start as the latency of the decoder, and gives them at the end, in
# frames that follow on from the timestamps and durations of the others.
FATE_AC4_FFPROBE-$(call DEMDEC, MPEGTS, AC4) += fate-ac4-ims
fate-ac4-ims: CMD = probeframes -show_entries frame=pts,duration,nb_samples,channel_layout -of csv $(TARGET_SAMPLES)/ac4/audio_id_ims_25fps.ts

# At 29.97 fps, frames of 1536 samples become 1601 or 1602 at 48 kHz, in a sequence of
# five that follows the sequence counter (TS 103 190-2 table 47). The first and last
# frames are shorter by the latency of the decoder.
FATE_AC4_FFPROBE-$(call DEMDEC, AC4, AC4) += fate-ac4-frame-length
fate-ac4-frame-length: CMD = probeframes -show_entries frame=nb_samples -of csv $(TARGET_SAMPLES)/ac4/audio_id_2ch_2997fps.ac4

FATE_SAMPLES_FFPROBE += $(FATE_AC4_FFPROBE-yes)
fate-ac4: $(FATE_AC4_FFPROBE-yes)
