/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / ADM sound renderer filter, based on libadm and
 *  libear, of the European Broadcasting Union.
 *
 *  A BW64 or WAV file may describe its channels with the Audio Definition Model:
 *  objects that move, loudspeakers, sound fields. adm_render.cpp renders them for
 *  two loudspeakers; this file only sees GPAC. The whole file comes in one
 *  packet, kept while the sound leaves about a second at a time.
 */

#include <emscripten/emscripten.h>
#include <gpac/filters.h>
#include <gpac/constants.h>
#include <string.h>

#include "adm_render.h"

typedef struct
{
	GF_FilterPid *ipid, *opid;
	AdmFile *adm;
	AdmInfo info;
	u64 cts;
} GF_ADMDecCtx;

static void admdec_set_format(GF_ADMDecCtx *ctx, u32 rate, u32 channels)
{
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_SAMPLE_RATE, &PROP_UINT(rate));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_TIMESCALE, &PROP_UINT(rate));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_NUM_CHANNELS, &PROP_UINT(channels));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CHANNEL_LAYOUT, &PROP_LONGUINT(channels == 1 ? GF_AUDIO_CH_FRONT_CENTER : GF_AUDIO_CH_FRONT_LEFT | GF_AUDIO_CH_FRONT_RIGHT));
}

static GF_Err admdec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_ADMDecCtx *ctx = gf_filter_get_udta(filter);

	if (is_remove)
	{
		adm_close(ctx->adm);
		ctx->adm = NULL;
		if (ctx->opid)
			gf_filter_pid_remove(ctx->opid);
		ctx->opid = NULL;
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;

	ctx->ipid = pid;
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);
	if (!ctx->opid)
	{
		ctx->opid = gf_filter_pid_new(filter);
		if (!ctx->opid)
			return GF_OUT_OF_MEM;
	}
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_AUDIO));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_RAW));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_AUDIO_FORMAT, &PROP_UINT(GF_AUDIO_FMT_S16));
	/* replaced once the file is read */
	admdec_set_format(ctx, 48000, 2);
	return GF_OK;
}

static const char *admdec_error(int e)
{
	switch (e)
	{
	case ADM_ERR_CODEC: return "The samples of this WAV file are neither PCM nor G.711";
	case ADM_ERR_CHANNELS: return "Many channels, and no description that can be read";
	case ADM_ERR_MEMORY: return "Out of memory";
	case ADM_ERR_EMPTY: return "The description names none of the channels of this file";
	default: return "Not a WAV, RF64 or BW64 file";
	}
}

static GF_Err admdec_process(GF_Filter *filter)
{
	GF_ADMDecCtx *ctx = gf_filter_get_udta(filter);
	GF_FilterPacket *pck, *dst;
	const u8 *data;
	u8 *out;
	u32 size, count;
	int n, err = 0;

	if (!ctx->ipid)
		return GF_OK;
	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			gf_filter_pid_set_eos(ctx->opid);
			return GF_EOS;
		}
		return GF_OK;
	}
	if (!ctx->adm)
	{
		data = gf_filter_pck_get_data(pck, &size);
		ctx->adm = data ? adm_open(data, size, &err) : NULL;
		if (!ctx->adm)
		{
			GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[ADMDec] %s\n", admdec_error(err)));
			gf_filter_pid_drop_packet(ctx->ipid);
			gf_filter_setup_failure(filter, err == ADM_ERR_MEMORY ? GF_OUT_OF_MEM : GF_NON_COMPLIANT_BITSTREAM);
			return GF_NON_COMPLIANT_BITSTREAM;
		}
		adm_info(ctx->adm, &ctx->info);
		if (ctx->info.warning[0])
			GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[ADMDec] The description of the channels cannot be read: %s\n", ctx->info.warning));
		if (ctx->info.ignored)
			GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[ADMDec] %u channel(s) of a kind that is not rendered\n", ctx->info.ignored));
		GF_LOG(GF_LOG_INFO, GF_LOG_CODEC, ("[ADMDec] %u channels at %u Hz: %u object(s), %u loudspeaker(s), %u sound field(s) %s\n", ctx->info.channels_in, ctx->info.rate, ctx->info.objects, ctx->info.speakers, ctx->info.fields, ctx->info.programme));
		admdec_set_format(ctx, ctx->info.rate, ctx->info.channels);
		gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_DURATION, &PROP_FRAC64_INT(ctx->info.samples, ctx->info.rate));
		ctx->cts = 0;
	}

	count = ctx->info.rate;
	if (ctx->cts + count > ctx->info.samples)
		count = (u32)(ctx->info.samples - ctx->cts);
	if (count)
	{
		dst = gf_filter_pck_new_alloc(ctx->opid, count * ctx->info.channels * 2, &out);
		if (!dst)
			return GF_OUT_OF_MEM;
		n = adm_render(ctx->adm, (int16_t *)out, count);
		if (n != (int)count)
		{
			GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[ADMDec] %s\n", admdec_error(n)));
			gf_filter_pck_discard(dst);
			ctx->cts = ctx->info.samples;
		}
		else
		{
			gf_filter_pck_set_cts(dst, ctx->cts);
			gf_filter_pck_set_duration(dst, count);
			gf_filter_pck_set_sap(dst, GF_FILTER_SAP_1);
			gf_filter_pck_send(dst);
			ctx->cts += count;
		}
	}
	if (ctx->cts < ctx->info.samples)
	{
		/* same packet, next second */
		gf_filter_post_process_task(filter);
		return GF_OK;
	}
	adm_close(ctx->adm);
	ctx->adm = NULL;
	gf_filter_pid_drop_packet(ctx->ipid);
	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

static void admdec_finalize(GF_Filter *filter)
{
	GF_ADMDecCtx *ctx = gf_filter_get_udta(filter);
	adm_close(ctx->adm);
}

/* The table of tracks and the description often come after the sound, out of
 * sight: any WAV file is taken, and mixed from its loudspeakers if it has none. */
static const char *admdec_probe_data(const u8 *data, u32 size, GF_FilterProbeScore *score)
{
	if (size < 20 || memcmp(data + 8, "WAVE", 4))
		return NULL;
	if (memcmp(data, "RIFF", 4) && memcmp(data, "RF64", 4) && memcmp(data, "BW64", 4))
		return NULL;
	*score = GF_FPROBE_SUPPORTED;
	return "audio/x-bw64";
}

static const GF_FilterCapability ADMDecCaps[] = {
	CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
	CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_FILE_EXT, "bw64|wav|rf64"),
	CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_MIME, "audio/x-bw64|audio/wav|audio/x-wav|audio/wave|audio/vnd.wave|audio/x-rf64"),
	CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_AUDIO),
	CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_RAW),
};

GF_FilterRegister ADMDecoderRegister = {
	.name = "admdec",
	GF_FS_SET_DESCRIPTION("ADM (BW64) sound renderer")
	GF_FS_SET_HELP("This filter renders in stereo the WAV, RF64 and BW64 files that describe their channels with the Audio Definition Model (ITU-R BS.2076): moving objects, loudspeaker beds and sound fields, as ITU-R BS.2127 says.")
	.private_size = sizeof(GF_ADMDecCtx),
	.flags = GF_FS_REG_HIDE_WEIGHT,
	SETCAPS(ADMDecCaps),
	.configure_pid = admdec_configure_pid,
	.process = admdec_process,
	.finalize = admdec_finalize,
	.probe_data = admdec_probe_data,
};

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE admdec_register(GF_FilterSession *session)
{
	return &ADMDecoderRegister;
}

#include "filter_register.h"
__attribute__((constructor))
void register_admdec(void) {
	gf_filter_auto_register("admdec", admdec_register);
}
