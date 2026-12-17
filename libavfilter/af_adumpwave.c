/*
 * Copyright (c) 2019 Dmytro Humeniuk
 *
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
 * @file
 * Reduce audio to a fixed number of loudness points, for drawing a waveform.
 *
 * Each point is the root mean square of the samples' levels, where a level is
 * 0 at -60 dBFS and below, and 1 at 0 dBFS. The points are scaled so that the
 * loudest one is 1.
 *
 * The length of the input does not have to be known. Levels are summed in
 * blocks of one sample at first. When BLOCKS_PER_POINT * width blocks are
 * full, neighbours are merged and the block size doubles, so memory use does
 * not depend on the length. At the end of the stream the blocks are spread
 * evenly over the points.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "libavutil/avstring.h"
#include "libavutil/channel_layout.h"
#include "libavutil/mem.h"
#include "libavutil/opt.h"
#include "audio.h"
#include "avfilter.h"
#include "filters.h"
#include "formats.h"

#define BLOCKS_PER_POINT 64

typedef struct ADumpwaveContext {
    const AVClass *class;
    int width;              /**< number of points */
    int64_t nb_samples;     /**< samples per point and channel, 0 to work it out at the end */
    char *filename;         /**< where to write the points as csv, or NULL */

    /* The "points" option: an array option is a pointer followed by its size. */
    float *points;
    unsigned nb_points;

    double *blocks;         /**< sum of the squared levels of each full block */
    int nb_blocks;          /**< number of full blocks */
    int max_blocks;
    int64_t block_size;     /**< samples per channel in a block */
    double sum;             /**< sum of the block being filled */
    int64_t count;          /**< samples per channel in the block being filled */

    int finished;
    FILE *dump_fp;
} ADumpwaveContext;

#define OFFSET(x) offsetof(ADumpwaveContext, x)
#define FLAGS AV_OPT_FLAG_AUDIO_PARAM|AV_OPT_FLAG_FILTERING_PARAM
#define EXPORT AV_OPT_FLAG_EXPORT|AV_OPT_FLAG_READONLY

static const AVOption adumpwave_options[] = {
    { "w", "set number of data values",  OFFSET(width), AV_OPT_TYPE_INT,  {.i64 = 1800}, 1, INT_MAX, FLAGS },
    { "width", "set number of data values",  OFFSET(width), AV_OPT_TYPE_INT,  {.i64 = 1800}, 1, INT_MAX, FLAGS },
    { "n", "set number of samples per value per channel, 0 to fit the whole input",  OFFSET(nb_samples), AV_OPT_TYPE_INT64,  {.i64 = 0}, 0, INT64_MAX, FLAGS },
    { "nb_samples", "set number of samples per value per channel, 0 to fit the whole input",  OFFSET(nb_samples), AV_OPT_TYPE_INT64,  {.i64 = 0}, 0, INT64_MAX, FLAGS },
    { "f", "set dump file", OFFSET(filename), AV_OPT_TYPE_STRING, { .str = NULL }, 0, 0, FLAGS },
    { "file", "set dump file", OFFSET(filename), AV_OPT_TYPE_STRING, { .str = NULL }, 0, 0, FLAGS },
    { "points", "data values, set at the end of the input", OFFSET(points), AV_OPT_TYPE_FLOAT|AV_OPT_TYPE_FLAG_ARRAY, { .arr = NULL }, 0, 1, FLAGS|EXPORT },
    { NULL }
};

AVFILTER_DEFINE_CLASS(adumpwave);

static av_cold int init(AVFilterContext *ctx)
{
    ADumpwaveContext *s = ctx->priv;

    if (!s->filename)
        return 0;

    if (!strcmp("-", s->filename)) {
        s->dump_fp = stdout;
    } else {
        s->dump_fp = fopen(s->filename, "w");
        if (!s->dump_fp) {
            int err = AVERROR(errno);
            av_log(ctx, AV_LOG_ERROR, "Could not open file %s: %s\n",
                   s->filename, av_err2str(err));
            return err;
        }
    }
    return 0;
}

static av_cold void uninit(AVFilterContext *ctx)
{
    ADumpwaveContext *s = ctx->priv;

    if (s->dump_fp && s->dump_fp != stdout)
        fclose(s->dump_fp);
    av_freep(&s->blocks);
}

static int config_input(AVFilterLink *inlink)
{
    ADumpwaveContext *s = inlink->dst->priv;

    /* A reconfigured link continues the same waveform. */
    if (s->blocks)
        return 0;

    if (s->nb_samples) {
        s->block_size = s->nb_samples;
        s->max_blocks = s->width;
    } else {
        s->block_size = 1;
        if (s->width > INT_MAX / BLOCKS_PER_POINT)
            return AVERROR(EINVAL);
        s->max_blocks = s->width * BLOCKS_PER_POINT;
    }

    s->blocks = av_calloc(s->max_blocks, sizeof(*s->blocks));
    if (!s->blocks)
        return AVERROR(ENOMEM);

    return 0;
}

/** The squared level of a sample. */
static inline float squared_level(float sample)
{
    float level;

    /* Also skips silence, whose logarithm is not finite, and NaN. */
    if (!(fabsf(sample) > 0.001f))
        return 0.f;

    level = log10f(fabsf(sample)) / 3.f + 1.f;
    return level * level;
}

/** Add one sample of all channels, given the mean of its squared levels. */
static inline void add_sample(ADumpwaveContext *s, double level)
{
    /* Only with a given nb_samples: the input is longer than it covers. */
    if (s->nb_blocks == s->max_blocks)
        return;

    s->sum += level;
    if (++s->count < s->block_size)
        return;

    s->blocks[s->nb_blocks++] = s->sum;
    s->sum   = 0;
    s->count = 0;

    if (s->nb_blocks == s->max_blocks && !s->nb_samples) {
        s->nb_blocks /= 2;
        for (int i = 0; i < s->nb_blocks; i++)
            s->blocks[i] = s->blocks[2 * i] + s->blocks[2 * i + 1];
        s->block_size *= 2;
    }
}

/** Spread the blocks evenly over the points. A block on the border of two points is split. */
static void fit_points(const ADumpwaveContext *s, float *points)
{
    const double total = (double)s->nb_blocks * s->block_size + s->count;

    for (int p = 0; p < s->width; p++) {
        const double start = total *  p      / s->width;
        const double end   = total * (p + 1) / s->width;
        double sum = 0;

        for (int b = start / s->block_size; b <= s->nb_blocks; b++) {
            const double block_start = (double)b * s->block_size;
            const double size  = b < s->nb_blocks ? s->block_size : s->count;
            const double value = b < s->nb_blocks ? s->blocks[b]  : s->sum;
            const double overlap = FFMIN(end, block_start + size) - FFMAX(start, block_start);

            if (block_start >= end)
                break;
            if (overlap > 0)
                sum += value * overlap / size;
        }
        points[p] = end > start ? sqrt(sum / (end - start)) : 0;
    }
}

static int finish(AVFilterContext *ctx)
{
    ADumpwaveContext *s = ctx->priv;
    float max = 0;

    av_freep(&s->points);
    s->nb_points = 0;
    s->points = av_calloc(s->width, sizeof(*s->points));
    if (!s->points)
        return AVERROR(ENOMEM);
    s->nb_points = s->width;

    if (s->nb_samples) {
        for (int i = 0; i < s->nb_blocks; i++)
            s->points[i] = sqrt(s->blocks[i] / s->block_size);
    } else {
        fit_points(s, s->points);
    }

    for (int i = 0; i < s->width; i++) {
        s->points[i] = FFMIN(s->points[i], 1.f);
        max = FFMAX(max, s->points[i]);
    }
    if (max > 0)
        for (int i = 0; i < s->width; i++)
            s->points[i] = FFMIN(s->points[i] / max, 1.f);

    if (s->dump_fp) {
        for (int i = 0; i < s->width; i++)
            fprintf(s->dump_fp, i == s->width - 1 ? "%f\n" : "%f,", s->points[i]);
        if (fflush(s->dump_fp))
            return AVERROR(errno);
    }
    return 0;
}

static int request_frame(AVFilterLink *outlink)
{
    AVFilterContext *ctx = outlink->src;
    ADumpwaveContext *s = ctx->priv;
    int ret = ff_request_frame(ctx->inputs[0]);

    if (ret == AVERROR_EOF && !s->finished) {
        int err = finish(ctx);
        s->finished = 1;
        if (err < 0)
            return err;
    }
    return ret;
}

static int filter_frame(AVFilterLink *inlink, AVFrame *frame)
{
    AVFilterContext *ctx = inlink->dst;
    ADumpwaveContext *s = ctx->priv;
    const int channels = frame->ch_layout.nb_channels;
    const int planar   = av_sample_fmt_is_planar(frame->format);

    for (int i = 0; i < frame->nb_samples; i++) {
        float sum = 0;

        for (int c = 0; c < channels; c++)
            sum += squared_level(planar ? ((const float *)frame->extended_data[c])[i]
                                        : ((const float *)frame->extended_data[0])[i * channels + c]);
        add_sample(s, sum / channels);
    }
    return ff_filter_frame(ctx->outputs[0], frame);
}

static const AVFilterPad adumpwave_inputs[] = {
    {
        .name          = "default",
        .type          = AVMEDIA_TYPE_AUDIO,
        .filter_frame  = filter_frame,
        .config_props  = config_input
    },
};

static const AVFilterPad adumpwave_outputs[] = {
    {
        .name          = "default",
        .type          = AVMEDIA_TYPE_AUDIO,
        .request_frame = request_frame,
    },
};

const FFFilter ff_af_adumpwave = {
    .p.name        = "adumpwave",
    .p.description = NULL_IF_CONFIG_SMALL("Reduce audio to a waveform of a fixed number of points"),
    .init          = init,
    .uninit        = uninit,
    .p.flags       = AVFILTER_FLAG_SUPPORT_TIMELINE_INTERNAL,
    .priv_size     = sizeof(ADumpwaveContext),
    .p.priv_class  = &adumpwave_class,
    FILTER_INPUTS(adumpwave_inputs),
    FILTER_OUTPUTS(adumpwave_outputs),
    FILTER_SAMPLEFMTS(AV_SAMPLE_FMT_FLT, AV_SAMPLE_FMT_FLTP),
};
