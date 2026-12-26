/*
 *  Rendering of ADM sound (Audio Definition Model, ITU-R BS.2076), carried by
 *  WAV, RF64 and BW64 files, for two loudspeakers. This interface borrows no
 *  type, from GPAC nor from the libraries.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#ifndef ADM_RENDER_H
#define ADM_RENDER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum
{
	ADM_ERR_FORMAT = -1,   /* not a WAV file, or damaged */
	ADM_ERR_CODEC = -2,    /* neither PCM nor G.711 */
	ADM_ERR_CHANNELS = -3, /* many channels, and nothing that says what they are */
	ADM_ERR_MEMORY = -4,
	ADM_ERR_EMPTY = -5     /* the description names no sound of this file */
};

typedef struct AdmFile AdmFile;

typedef struct
{
	uint32_t rate;
	uint32_t channels_in;  /* in the file */
	uint32_t channels;     /* of the output: 2, or 1 for a file of one channel without description */
	uint64_t samples;      /* per channel */
	uint32_t objects, speakers, fields; /* what is rendered: objects, loudspeaker channels, sound fields */
	uint32_t ignored;      /* channels of a kind that is not rendered */
	char programme[128];
	char warning[256];     /* why the description was not used, or empty */
} AdmInfo;

/* The data must stay in place until adm_close(). */
AdmFile *adm_open(const uint8_t *data, size_t size, int *error);
void adm_info(const AdmFile *f, AdmInfo *info);

/* Renders up to "samples" samples per channel, interleaved: the number made, 0
 * at the end, or an error. A mix that is too loud for 16 bits is turned down,
 * and comes back slowly. adm_render_float() leaves the levels as they are. */
int adm_render(AdmFile *f, int16_t *to, int samples);
int adm_render_float(AdmFile *f, float *to, int samples);

void adm_close(AdmFile *f);

#ifdef __cplusplus
}
#endif
#endif
