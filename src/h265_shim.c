/* Thin C bridge to x265 (encode) and libde265 (decode), compiled against their real headers
 * so the Rust side only sees plain pointers and ints. */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <x265.h>
#include <libde265/de265.h>

typedef struct {
    x265_param *param;
    x265_encoder *enc;
    x265_picture *pic;
    uint8_t *buf;
    size_t cap;
    int64_t pts;
} lw_h265_enc;

void lw_h265_enc_close(lw_h265_enc *h) {
    if (!h) return;
    if (h->enc) x265_encoder_close(h->enc);
    if (h->pic) x265_picture_free(h->pic);
    if (h->param) x265_param_free(h->param);
    free(h->buf);
    free(h);
}

/* Real-time, zero-latency settings: no B-frames, no lookahead, headers repeated on every keyframe
 * so a receiver that joins (or recovers) mid-stream can decode from the next IDR. */
lw_h265_enc *lw_h265_enc_open(int w, int h, int fps, int kbps, const char *preset) {
    lw_h265_enc *e = calloc(1, sizeof *e);
    if (!e) return NULL;
    e->param = x265_param_alloc();
    if (!e->param || x265_param_default_preset(e->param, preset, "zerolatency") < 0) goto fail;
    x265_param *p = e->param;
    p->sourceWidth = w;
    p->sourceHeight = h;
    p->fpsNum = (uint32_t)fps;
    p->fpsDenom = 1;
    p->internalCsp = X265_CSP_I420;
    p->rc.rateControlMode = X265_RC_ABR;
    p->rc.bitrate = kbps;
    p->rc.vbvMaxBitrate = kbps;
    p->rc.vbvBufferSize = kbps / 2; /* half a second of buffer: bounds bursts on the radio */
    p->keyframeMax = fps * 2;
    p->bRepeatHeaders = 1;
    p->bAnnexB = 1;
    p->logLevel = X265_LOG_NONE;
    e->enc = x265_encoder_open(p);
    if (!e->enc) goto fail;
    e->pic = x265_picture_alloc();
    if (!e->pic) goto fail;
    x265_picture_init(p, e->pic);
    return e;
fail:
    lw_h265_enc_close(e);
    return NULL;
}

/* Returns 1 with *out/*len/*key set, 0 when nothing came out, -1 on error.
 * *out stays valid until the next call. */
int lw_h265_enc_encode(lw_h265_enc *e, const uint8_t *y, const uint8_t *u, const uint8_t *v, int ys, int cs,
                       int force_idr, const uint8_t **out, size_t *len, int *key) {
    x265_picture *pic = e->pic;
    pic->planes[0] = (void *)y;
    pic->planes[1] = (void *)u;
    pic->planes[2] = (void *)v;
    pic->stride[0] = ys;
    pic->stride[1] = cs;
    pic->stride[2] = cs;
    pic->pts = e->pts++;
    pic->sliceType = force_idr ? X265_TYPE_IDR : X265_TYPE_AUTO;
    x265_nal *nals = NULL;
    uint32_t n = 0;
    x265_picture pic_out;
    x265_picture_init(e->param, &pic_out);
    int r = x265_encoder_encode(e->enc, &nals, &n, pic, &pic_out);
    if (r < 0) return -1;
    if (r == 0 || n == 0) return 0;
    size_t total = 0;
    for (uint32_t i = 0; i < n; i++) total += nals[i].sizeBytes;
    if (total > e->cap) {
        uint8_t *b = realloc(e->buf, total);
        if (!b) return -1;
        e->buf = b;
        e->cap = total;
    }
    size_t off = 0;
    for (uint32_t i = 0; i < n; i++) {
        memcpy(e->buf + off, nals[i].payload, nals[i].sizeBytes);
        off += nals[i].sizeBytes;
    }
    *out = e->buf;
    *len = total;
    *key = IS_X265_TYPE_I(pic_out.sliceType);
    return 1;
}

void *lw_h265_dec_new(void) {
    de265_decoder_context *d = de265_new_decoder();
    if (d) de265_start_worker_threads(d, 0); /* 0 = decode synchronously on the calling thread */
    return d;
}

void lw_h265_dec_free(void *d) {
    if (d) de265_free_decoder((de265_decoder_context *)d);
}

/* Feed one complete frame (Annex-B). Returns 1 with the planes of a decoded 8-bit 4:2:0 picture,
 * 0 when no picture is ready yet, -1 on a stream error. Planes stay valid until the next call. */
int lw_h265_dec_decode(void *ctx, const uint8_t *data, size_t len, const uint8_t **y, const uint8_t **u,
                       const uint8_t **v, int *ys, int *cs, int *w, int *h) {
    de265_decoder_context *d = (de265_decoder_context *)ctx;
    if (!de265_isOK(de265_push_data(d, data, (int)len, 0, NULL))) return -1;
    de265_push_end_of_frame(d); /* frame is complete: let it come out now, not after the next one */
    /* Stop as soon as a picture is ready: libde265 keeps reporting "more" while a finished picture waits
     * in its output queue. The cap guarantees hostile or broken input can never hang the caller. */
    int more = 1;
    for (int guard = 0; more && guard < 100000; guard++) {
        de265_error err = de265_decode(d, &more);
        if (err == DE265_ERROR_WAITING_FOR_INPUT_DATA) break;
        if (!de265_isOK(err)) return -1;
        if (de265_peek_next_picture(d)) break;
    }
    const struct de265_image *img = de265_get_next_picture(d);
    if (!img) return 0;
    if (de265_get_chroma_format(img) != de265_chroma_420 || de265_get_bits_per_pixel(img, 0) != 8) return -1;
    int vs = 0;
    *y = de265_get_image_plane(img, 0, ys);
    *u = de265_get_image_plane(img, 1, cs);
    *v = de265_get_image_plane(img, 2, &vs);
    *w = de265_get_image_width(img, 0);
    *h = de265_get_image_height(img, 0);
    return 1;
}
