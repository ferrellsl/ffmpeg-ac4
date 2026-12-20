/*
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

/**
 * Decode one packet carrying AV_PKT_DATA_SKIP_SAMPLES and print how many
 * samples are output, for skips at the start and padding at the end of the
 * frame, alone, together and overlapping.
 */

#include <stdio.h>
#include <string.h>

#include "libavcodec/avcodec.h"
#include "libavutil/adler32.h"
#include "libavutil/channel_layout.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/macros.h"

#define FRAME_SAMPLES 1000

static uint32_t frame_checksum(uint32_t sum, const AVFrame *frame)
{
    const int channels = frame->ch_layout.nb_channels;
    const int planar = av_sample_fmt_is_planar(frame->format);

    for (int j = 0; j < frame->nb_samples; j++)
        for (int ch = 0; ch < channels; ch++) {
            const int16_t *samples = (const int16_t *)frame->extended_data[planar ? ch : 0];
            uint8_t sample[2];
            AV_WL16(sample, samples[planar ? j : j * channels + ch]);
            sum = av_adler32_update(sum, sample, sizeof(sample));
        }
    return sum;
}

static int make_trimmed_packet(AVPacket *pkt, int size, uint32_t skip, uint32_t discard)
{
    uint8_t *side;
    int ret = av_new_packet(pkt, size);
    if (ret < 0)
        return ret;
    memset(pkt->data, 0, size);
    side = av_packet_new_side_data(pkt, AV_PKT_DATA_SKIP_SAMPLES, 10);
    if (!side)
        return AVERROR(ENOMEM);
    AV_WL32(side, skip);
    AV_WL32(side + 4, discard);
    return 0;
}

static int decoded_samples(const AVCodec *codec, int size, uint32_t skip, uint32_t discard,
                           int drain)
{
    int ilbc = codec && codec->id == AV_CODEC_ID_ILBC;
    AVCodecContext *ctx = NULL;
    AVPacket *pkt = NULL;
    AVFrame *frame = NULL;
    uint32_t sum = 0;
    int nb_samples = 0;
    int ret;

    ctx   = avcodec_alloc_context3(codec);
    pkt   = av_packet_alloc();
    frame = av_frame_alloc();
    if (!codec || !ctx || !pkt || !frame) {
        ret = AVERROR(ENOMEM);
        goto end;
    }

    ctx->sample_rate  = ilbc ? 8000 : 48000;
    ctx->pkt_timebase = (AVRational){ 1, ctx->sample_rate };
    ctx->block_align  = ilbc ? 38 : 0;
    if (ilbc)
        ctx->max_samples = 160;
    av_channel_layout_default(&ctx->ch_layout, 1);
    ret = avcodec_open2(ctx, codec, NULL);
    if (ret < 0)
        goto end;

    ret = make_trimmed_packet(pkt, size, skip, discard);
    if (ret < 0)
        goto end;
    if (ilbc) {
        for (int i = 0; i < size / 38; i++) {
            pkt->data[38 * i + 2] = 0x07; /* start index 1, scalar state first */
            pkt->data[38 * i + 3] = (i + 1) << 5;
        }
    }
    pkt->pts = ilbc ? 1000 : 0;
    if (ilbc && !drain) {
        /* Replay the packet after flushing a decoder with predictor history. */
        ret = avcodec_send_packet(ctx, pkt);
        if (ret < 0)
            goto end;
        while ((ret = avcodec_receive_frame(ctx, frame)) >= 0)
            av_frame_unref(frame);
        if (ret != AVERROR(EAGAIN))
            goto end;
        avcodec_flush_buffers(ctx);
    }

    ret = avcodec_send_packet(ctx, pkt);
    if (ret < 0)
        goto end;
    if (drain) {
        ret = avcodec_send_packet(ctx, NULL);
        if (ret < 0)
            goto end;
    }
    while ((ret = avcodec_receive_frame(ctx, frame)) >= 0) {
        if (ilbc)
            sum = frame_checksum(sum, frame);
        nb_samples += frame->nb_samples;
        av_frame_unref(frame);
    }
    ret = ret == (drain ? AVERROR_EOF : AVERROR(EAGAIN)) ? nb_samples : ret;
    if (ilbc && ret >= 0)
        printf("adler %08"PRIx32"\n", sum);

end:
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    return ret;
}

static int test_blocks(const char *name)
{
    static const struct {
        enum AVCodecID id;
        int block_align, channels, bits, size, skip, discard, short_block;
    } configs[] = {
        { AV_CODEC_ID_GSM_MS,        65, 1, 0, 130, 40,  80 },
        /* Five 10-byte blocks despite the declared 8-byte alignment. */
        { AV_CODEC_ID_G729,           8, 1, 0,  50,  0,  20 },
        /* Two full blocks and a half block, trimmed in the half block. */
        { AV_CODEC_ID_ADPCM_MS,      64, 2, 4, 160,  0,  16, 1 },
        { AV_CODEC_ID_ADPCM_IMA_WAV, 64, 1, 4, 160,  0,  40, 1 },
        { AV_CODEC_ID_ADPCM_IMA_QT,  68, 2, 4, 136, 40,  16 },
    };
    const AVCodec *codec = avcodec_find_decoder_by_name(name);
    AVCodecContext *ctx = avcodec_alloc_context3(codec);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *frame = av_frame_alloc();
    unsigned i = 0;
    int ret = AVERROR(ENOMEM);

    while (codec && i < FF_ARRAY_ELEMS(configs) && configs[i].id != codec->id)
        i++;
    if (!codec || i == FF_ARRAY_ELEMS(configs) || !ctx || !pkt || !frame)
        goto end;
    ctx->sample_rate  = 8000;
    ctx->pkt_timebase = (AVRational){ 1, ctx->sample_rate };
    ctx->block_align  = configs[i].block_align;
    ctx->bits_per_coded_sample = configs[i].bits;
    av_channel_layout_default(&ctx->ch_layout, configs[i].channels);
    ret = avcodec_open2(ctx, codec, NULL);
    if (ret < 0)
        goto end;

    if (codec->id == AV_CODEC_ID_GSM_MS) {
        AVCodecParameters par = { .codec_id = AV_CODEC_ID_GSM, .sample_rate = 8000 };
        printf("GSM without alignment, estimated samples: %d\n", av_get_audio_frame_duration2(&par, 66));
    }
    /* Decode one packet of several coded blocks and print each output frame. */
    ret = make_trimmed_packet(pkt, configs[i].size, configs[i].skip, configs[i].discard);
    if (ret < 0)
        goto end;
    if (codec->id == AV_CODEC_ID_G729)
        for (int j = 0; j < pkt->size; j++)
            pkt->data[j] = j + 1;
    if (codec->id == AV_CODEC_ID_ADPCM_IMA_QT)
        for (int j = 34; j < pkt->size; j += 68)
            AV_WB16(pkt->data + j, 256); /* Nonzero right-channel predictor. */
    pkt->pts = pkt->dts = 1000;
    pkt->duration = av_get_audio_frame_duration(ctx, pkt->size);
    if (configs[i].short_block)
        printf("short final block, discard %d, estimated samples: %"PRId64"\n",
               configs[i].discard, pkt->duration);
    else
        printf("grouped %s, estimated samples: %"PRId64"\n", codec->name, pkt->duration);

    ret = avcodec_send_packet(ctx, pkt);
    if (ret < 0)
        goto end;
    while ((ret = avcodec_receive_frame(ctx, frame)) >= 0) {
        printf("%d samples, pts=%"PRId64", %08"PRIx32", duration=%"PRId64"\n",
               frame->nb_samples, frame->pts, frame_checksum(1, frame), frame->duration);
        av_frame_unref(frame);
    }
    if (ret == AVERROR(EAGAIN))
        ret = 0;

end:
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    if (ret < 0)
        fprintf(stderr, "decoding failed: %s\n", av_err2str(ret));
    return ret < 0;
}

/* One independent 50 fps mono ASF frame with no coded spectral bands.
 * The sequence counter occupies bits 2 through 11 of the raw frame. */
static const uint8_t ac4_silent_frame[] = {
    0x00, 0x15, 0xf4, 0x00, 0x00, 0x20, 0x80, 0x00, 0x06, 0x30, 0x19, 0x00,
};

/* The same audio twice, as two substreams, with presentation_id 1 for the first one. Bits 27 and 28
 * hold presentation_id, and bits 46 and 47 the substream_index. */
static const uint8_t ac4_two_substreams[] = {
    0x00, 0x15, 0xf4, 0x28, 0x00, 0x04, 0x20, 0x0a, 0x01, 0x40, 0x00, 0x06,
    0x30, 0x19, 0x00, 0x00, 0x06, 0x30, 0x19, 0x00,
};

static const struct {
    const char *name;
    int packets;            ///< frames sent
    int sync_frames;        ///< send this many frames, from sync_start on, as sync frames of one packet
    int lost;               ///< this frame is not sent
    int no_pts;             ///< only the first packet has a timestamp
    struct {
        int packet;
        unsigned skip, discard;
        int flags;
    } trim[2];
    int sync_start;
    int dependent_first;    ///< the first sync frame of the packet is not an I-frame
    int splice_2997;        ///< a splice at 29.97 fps, with sequence counters 0 and 2
    int move;               ///< use the other substream from this frame on, with
    int new_id;             ///< this presentation_id
} ac4_cases[] = {
    /* Together, the two cuts cover one drain block. */
    { "drain block",    20, 1, -1, 0, { { 17, 0, 285 }, { 18, 0, 960 } } },
    /* The two trims overlap and together cover the first packet. */
    { "overlap",         3, 1, -1, 0, { {  0, 800, 500 } } },
    { "skip",           20, 1, -1, 0, { { 10, 1500, 0 } } },
    { "discard flag",   20, 1, -1, 0, { { 10, 0, 0, AV_PKT_FLAG_DISCARD }, { 19, 0, 0, AV_PKT_FLAG_DISCARD } } },
    { "sync frames",    20, 3, -1, 0, { {  5, 0, 2500 } }, .sync_start = 5 },
    { "lost, no pts",   20, 1, 10, 1 },
    /* The first 960 samples cannot be decoded. The skip extends 540 samples into the I-frame. */
    { "dependent start", 4, 4, -1, 0, { {  0, 1500, 0 } }, .dependent_first = 1 },
    /* Counters 0 and 2 give two 1601-sample frames. Drop the last sample. */
    { "splice",          2, 2, -1, 0, { {  0, 0, 1 } }, .splice_2997 = 1 },
    /* The presentation goes on in the other substream, or another one starts there. */
    { "moved",          20, 1, -1, 0, .move = 10, .new_id = 1 },
    { "other audio",    20, 1, -1, 0, .move = 10, .new_id = 2 },
};

/* Print what comes out as runs of samples with continuous timestamps. */
static int ac4_trim(int idx)
{
    const AVCodec *codec = avcodec_find_decoder(AV_CODEC_ID_AC4);
    AVCodecContext *ctx = avcodec_alloc_context3(codec);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *frame = av_frame_alloc();
    const int nb_packets = ac4_cases[idx].packets;
    const uint8_t *raw_frame = ac4_cases[idx].move ? ac4_two_substreams : ac4_silent_frame;
    const int size = ac4_cases[idx].move ? sizeof(ac4_two_substreams) : sizeof(ac4_silent_frame);
    int64_t start = AV_NOPTS_VALUE, end = AV_NOPTS_VALUE;
    int ret = AVERROR(ENOMEM);

    if (!codec || !ctx || !pkt || !frame)
        goto end;

    ctx->pkt_timebase = (AVRational){ 1, 48000 };
    ret = avcodec_open2(ctx, codec, NULL);
    if (ret < 0)
        goto end;

    printf("AC-4 %s:", ac4_cases[idx].name);
    for (int i = 0, nb; i <= nb_packets; i += nb) {
        nb = i == ac4_cases[idx].sync_start ? ac4_cases[idx].sync_frames : 1;
        if (i == ac4_cases[idx].lost)
            continue;
        if (i < nb_packets) {
            const int header = nb > 1 ? 4 : 0;

            ret = av_new_packet(pkt, nb * (header + size));
            if (ret < 0)
                goto end;
            for (int k = 0; k < nb; k++) {
                uint8_t *data = pkt->data + k * (header + size);

                if (header) {
                    AV_WB16(data, 0xAC40);
                    AV_WB16(data + 2, size);
                    data += header;
                }
                memcpy(data, raw_frame, size);
                data[0] = (i + k + 1) >> 4;
                data[1] = (((i + k + 1) & 15) << 4) | (raw_frame[1] & 15);
                if (ac4_cases[idx].dependent_first && !k) {
                    data[2] &= ~0x20;       // b_iframe_global
                    data[5] &= ~0x20;       // b_audio_ndot
                }
                if (ac4_cases[idx].splice_2997) {
                    data[1] = (k ? 0x20 : 0) | 4;   // sequence_counter and frame_rate_index 3
                    data[9] = 0x20;                 // long_frame, no coded bands
                    data[10] = 0;
                }
                if (ac4_cases[idx].move && i >= ac4_cases[idx].move) {
                    data[3]  = (data[3] & ~0x18) | ac4_cases[idx].new_id << 3;
                    data[5] |= 1;           // substream_index
                }
            }
            pkt->pts = i && ac4_cases[idx].no_pts ? AV_NOPTS_VALUE : i * 960;

            for (int k = 0; k < FF_ARRAY_ELEMS(ac4_cases[idx].trim); k++) {
                const unsigned skip    = ac4_cases[idx].trim[k].skip;
                const unsigned discard = ac4_cases[idx].trim[k].discard;
                uint8_t *side;

                if (i != ac4_cases[idx].trim[k].packet)
                    continue;
                pkt->flags |= ac4_cases[idx].trim[k].flags;
                if (!skip && !discard)
                    continue;
                side = av_packet_new_side_data(pkt, AV_PKT_DATA_SKIP_SAMPLES, 10);
                if (!side) {
                    ret = AVERROR(ENOMEM);
                    goto end;
                }
                AV_WL32(side, skip);
                AV_WL32(side + 4, discard);
                AV_WL16(side + 8, 0);
            }
        }

        ret = avcodec_send_packet(ctx, i < nb_packets ? pkt : NULL);
        av_packet_unref(pkt);
        if (ret < 0)
            goto end;

        while ((ret = avcodec_receive_frame(ctx, frame)) >= 0) {
            if (frame->pts == AV_NOPTS_VALUE) {
                printf(" NOPTS+%d", frame->nb_samples);
                av_frame_unref(frame);
                continue;
            }
            if (frame->pts != end) {
                if (end != AV_NOPTS_VALUE)
                    printf(" %"PRId64"-%"PRId64, start, end);
                start = frame->pts;
            }
            end = frame->pts + frame->nb_samples;
            av_frame_unref(frame);
        }
        if (ret != (i < nb_packets ? AVERROR(EAGAIN) : AVERROR_EOF))
            goto end;
    }

    if (end != AV_NOPTS_VALUE)
        printf(" %"PRId64"-%"PRId64, start, end);
    printf("\n");
    ret = 0;

end:
    av_frame_free(&frame);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    return ret;
}

int main(int argc, char **argv)
{
    static const uint32_t cases[][2] = {
        {   0,    0 },
        { 300,    0 },
        {   0,  400 },
        { 300,  400 },
        { 300,  700 },
        { 300,  800 },
        { 300, 1100 },
    };

    if (argc > 1 && !strcmp(argv[1], "ac4")) {
        for (int i = 0; i < FF_ARRAY_ELEMS(ac4_cases); i++)
            if (ac4_trim(i) < 0)
                return 1;
        return 0;
    }

    if (argc > 1 && (!strcmp(argv[1], "ilbc") || !strcmp(argv[1], "libilbc"))) {
        const AVCodec *codec = avcodec_find_decoder_by_name(argv[1]);
        static const int blocks[][4] = {
            { 3,  10,  20, 1 },
            { 7, 960,   0, 1 }, /* Six skipped blocks, then a retained frame and EOF. */
            { 7, 960,   0, 0 }, /* Same prefix, but without draining or queuing input. */
        };
        for (int i = 0; i < FF_ARRAY_ELEMS(blocks); i++) {
            int ret = decoded_samples(codec, 38 * blocks[i][0], blocks[i][1], blocks[i][2],
                                      blocks[i][3]);
            if (ret < 0) {
                fprintf(stderr, "decoding failed: %s\n", av_err2str(ret));
                return 1;
            }
            printf("ilbc %d blocks skip %d discard %d%s: %d samples\n",
                   blocks[i][0], blocks[i][1], blocks[i][2],
                   blocks[i][3] ? "" : " (live after flush)", ret);
        }
        return 0;
    }
    if (argc > 1)
        return test_blocks(argv[1]);

    for (int i = 0; i < FF_ARRAY_ELEMS(cases); i++) {
        int ret = decoded_samples(avcodec_find_decoder(AV_CODEC_ID_PCM_S16LE), FRAME_SAMPLES * 2,
                                  cases[i][0], cases[i][1], 1);
        if (ret < 0) {
            fprintf(stderr, "decoding failed: %s\n", av_err2str(ret));
            return 1;
        }
        printf("frame %d skip %4"PRIu32" discard %4"PRIu32": %d samples\n",
               FRAME_SAMPLES, cases[i][0], cases[i][1], ret);
    }
    return 0;
}
