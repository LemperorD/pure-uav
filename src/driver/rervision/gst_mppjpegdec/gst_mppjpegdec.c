// libjpeg-turbo backed drop-in replacement for Rockchip's `mppjpegdec` GStreamer element.
// Allows RK3588's `libscam.so` (which hardcodes `appsrc ! jpegparse ! mppjpegdec format=23|15 ! queue ! appsink`)
// to run unmodified on non-Rockchip ARM64 boards such as Orange Pi Zero 3W (Allwinner A733 / Debian 11).

#include <gst/gst.h>

#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <jerror.h>
#include <jpeglib.h>

#ifndef PACKAGE
#define PACKAGE "pure_uav_mppjpegdec"
#endif

// GstVideoFormat numeric values used by RK35 libscam.so (`format=15` RGB, `format=23` NV12).
#define MPP_FMT_AUTO 0
#define MPP_FMT_RGB 15
#define MPP_FMT_BGR 16
#define MPP_FMT_NV12 23

#define GST_TYPE_MPP_JPEG_DEC (gst_mpp_jpeg_dec_get_type())
G_DECLARE_FINAL_TYPE(GstMppJpegDec, gst_mpp_jpeg_dec, GST, MPP_JPEG_DEC, GstElement)

GST_DEBUG_CATEGORY_STATIC(gst_mpp_jpeg_dec_debug);
#define GST_CAT_DEFAULT gst_mpp_jpeg_dec_debug

typedef struct {
    struct jpeg_error_mgr pub;
    jmp_buf setjmp_buffer;
    GstElement* element;
    gboolean frame_corrupt;
} MppJpegErrorMgr;

struct _GstMppJpegDec {
    GstElement element;

    GstPad* sinkpad;
    GstPad* srcpad;

    GMutex lock;
    gint format;
    gboolean gray_only;
    gboolean fast_dct;

    gint fps_n;
    gint fps_d;

    gint negotiated_width;
    gint negotiated_height;
    gint negotiated_format;
    gint negotiated_fps_n;
    gint negotiated_fps_d;

    struct jpeg_decompress_struct cinfo;
    MppJpegErrorMgr jerr;
    gboolean jpeg_initialized;

    uint8_t* y_scratch;
    size_t y_scratch_cap;
    uint8_t* u_scratch;
    size_t u_scratch_cap;
    uint8_t* v_scratch;
    size_t v_scratch_cap;
    uint8_t* rgb_scratch;
    size_t rgb_scratch_cap;
};

enum {
    PROP_0,
    PROP_FORMAT,
};

static GstStaticPadTemplate sink_factory = GST_STATIC_PAD_TEMPLATE(
    "sink", GST_PAD_SINK, GST_PAD_ALWAYS, GST_STATIC_CAPS("image/jpeg"));

static GstStaticPadTemplate src_factory = GST_STATIC_PAD_TEMPLATE(
    "src", GST_PAD_SRC, GST_PAD_ALWAYS,
    GST_STATIC_CAPS("video/x-raw, "
                    "format = (string) { NV12, RGB, BGR }, "
                    "width = (int) [ 1, 2147483647 ], "
                    "height = (int) [ 1, 2147483647 ], "
                    "framerate = (fraction) [ 0/1, 2147483647/1 ]"));

G_DEFINE_TYPE(GstMppJpegDec, gst_mpp_jpeg_dec, GST_TYPE_ELEMENT)

static void mpp_jpeg_error_exit(j_common_ptr cinfo) {
    MppJpegErrorMgr* err = (MppJpegErrorMgr*)cinfo->err;
    char msg[JMSG_LENGTH_MAX];
    (*cinfo->err->format_message)(cinfo, msg);
    if (err->element != NULL) {
        GST_WARNING_OBJECT(err->element, "libjpeg decode error: %s", msg);
    }
    longjmp(err->setjmp_buffer, 1);
}

static void mpp_jpeg_output_message(j_common_ptr cinfo) {
    MppJpegErrorMgr* err = (MppJpegErrorMgr*)cinfo->err;
    switch (cinfo->err->msg_code) {
        case JWRN_HIT_MARKER:
        case JWRN_HUFF_BAD_CODE:
        case JWRN_JPEG_EOF:
        case JWRN_MUST_RESYNC:
        case JWRN_NOT_SEQUENTIAL:
            err->frame_corrupt = TRUE;
            break;
        default:
            break;
    }
    char msg[JMSG_LENGTH_MAX];
    (*cinfo->err->format_message)(cinfo, msg);
    if (err->element != NULL) {
        if (err->frame_corrupt) {
            GST_WARNING_OBJECT(err->element, "dropping corrupt JPEG frame: %s", msg);
        } else {
            GST_DEBUG_OBJECT(err->element, "libjpeg notice: %s", msg);
        }
    }
}

static gboolean env_flag_enabled(const char* name) {
    const char* val = g_getenv(name);
    if (val == NULL || val[0] == '\0') {
        return FALSE;
    }
    return (strcmp(val, "1") == 0 || g_ascii_strcasecmp(val, "true") == 0 || g_ascii_strcasecmp(val, "yes") == 0);
}

static gint normalize_format(gint req_fmt, GstElement* elem) {
    switch (req_fmt) {
        case MPP_FMT_AUTO:
        case MPP_FMT_NV12:
            return MPP_FMT_NV12;
        case MPP_FMT_RGB:
            return MPP_FMT_RGB;
        case MPP_FMT_BGR:
            return MPP_FMT_BGR;
        default:
            if (elem != NULL) {
                GST_WARNING_OBJECT(elem, "unsupported format=%d, falling back to NV12 (23)", req_fmt);
            }
            return MPP_FMT_NV12;
    }
}

static const char* format_to_gst_string(gint fmt) {
    switch (fmt) {
        case MPP_FMT_RGB:
            return "RGB";
        case MPP_FMT_BGR:
            return "BGR";
        case MPP_FMT_NV12:
        default:
            return "NV12";
    }
}

static gboolean ensure_buffer(uint8_t** ptr, size_t* cap, size_t needed) {
    if (*cap >= needed) {
        return TRUE;
    }
    uint8_t* next = (uint8_t*)realloc(*ptr, needed);
    if (next == NULL) {
        return FALSE;
    }
    *ptr = next;
    *cap = needed;
    return TRUE;
}

static inline uint8_t clamp_u8(int v) {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

static void rgb24_to_nv12_fallback(const uint8_t* rgb, int w, int h, uint8_t* dst, gboolean gray_only) {
    uint8_t* dst_y = dst;
    uint8_t* dst_uv = dst + (size_t)w * (size_t)h;

    for (int y = 0; y < h; ++y) {
        const uint8_t* src_row = rgb + (size_t)y * (size_t)w * 3U;
        uint8_t* y_row = dst_y + (size_t)y * (size_t)w;
        for (int x = 0; x < w; ++x) {
            const int r = src_row[3 * x];
            const int g = src_row[3 * x + 1];
            const int b = src_row[3 * x + 2];
            // Full-range JPEG BT.601 Y
            y_row[x] = clamp_u8((77 * r + 150 * g + 29 * b + 128) >> 8);
        }
    }

    if (gray_only) {
        memset(dst_uv, 128, (size_t)w * (size_t)(h / 2));
        return;
    }

    const int half_w = w / 2;
    const int half_h = h / 2;
    for (int by = 0; by < half_h; ++by) {
        const uint8_t* r0 = rgb + (size_t)(2 * by) * (size_t)w * 3U;
        const uint8_t* r1 = rgb + (size_t)(2 * by + 1) * (size_t)w * 3U;
        uint8_t* uv = dst_uv + (size_t)by * (size_t)w;
        for (int bx = 0; bx < half_w; ++bx) {
            const int o0 = 6 * bx;
            const int o1 = o0 + 3;
            const int r = (r0[o0] + r0[o1] + r1[o0] + r1[o1] + 2) >> 2;
            const int g = (r0[o0 + 1] + r0[o1 + 1] + r1[o0 + 1] + r1[o1 + 1] + 2) >> 2;
            const int b = (r0[o0 + 2] + r0[o1 + 2] + r1[o0 + 2] + r1[o1 + 2] + 2) >> 2;
            uv[2 * bx] = clamp_u8(((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128);
            uv[2 * bx + 1] = clamp_u8(((128 * r - 107 * g - 21 * b + 128) >> 8) + 128);
        }
    }
}

static gboolean read_jpeg_header_locked(GstMppJpegDec* self, const uint8_t* in_data, size_t in_size,
                                        gint* out_w, gint* out_h) {
    self->jerr.frame_corrupt = FALSE;
    self->jerr.pub.num_warnings = 0;
    struct jpeg_decompress_struct* volatile cinfo_v = &self->cinfo;
    if (setjmp(self->jerr.setjmp_buffer)) {
        jpeg_abort_decompress(cinfo_v);
        return FALSE;
    }

    jpeg_mem_src(cinfo_v, in_data, (unsigned long)in_size);
    if (jpeg_read_header(cinfo_v, TRUE) != JPEG_HEADER_OK) {
        jpeg_abort_decompress(cinfo_v);
        return FALSE;
    }

    *out_w = (gint)cinfo_v->image_width;
    *out_h = (gint)cinfo_v->image_height;
    return TRUE;
}

static gboolean decode_nv12_raw_locked(GstMppJpegDec* self, int w, int h, uint8_t* dst, gboolean gray_only) {
    struct jpeg_decompress_struct* cinfo = &self->cinfo;
    const int v0 = cinfo->comp_info[0].v_samp_factor;
    const int mcu_h = v0 * DCTSIZE;  // 8 for 4:2:2, 16 for 4:2:0
    const int y_stride = ((w + 15) / 16) * 16;
    const int c_stride = y_stride / 2;
    const int half_w = w / 2;

    if (!ensure_buffer(&self->y_scratch, &self->y_scratch_cap, (size_t)mcu_h * (size_t)y_stride) ||
        !ensure_buffer(&self->u_scratch, &self->u_scratch_cap, (size_t)DCTSIZE * (size_t)c_stride) ||
        !ensure_buffer(&self->v_scratch, &self->v_scratch_cap, (size_t)DCTSIZE * (size_t)c_stride)) {
        jpeg_abort_decompress(cinfo);
        return FALSE;
    }

    cinfo->out_color_space = JCS_YCbCr;
    cinfo->raw_data_out = TRUE;
    cinfo->dct_method = self->fast_dct ? JDCT_IFAST : JDCT_ISLOW;

    jpeg_start_decompress(cinfo);

    uint8_t* dst_y = dst;
    uint8_t* dst_uv = dst + (size_t)w * (size_t)h;

    JSAMPROW y_rows[16];
    JSAMPROW u_rows[8];
    JSAMPROW v_rows[8];
    JSAMPARRAY planes[3] = {y_rows, u_rows, v_rows};

    for (int r = 0; r < DCTSIZE; ++r) {
        u_rows[r] = self->u_scratch + (size_t)r * (size_t)c_stride;
        v_rows[r] = self->v_scratch + (size_t)r * (size_t)c_stride;
    }

    const gboolean direct_y_ok = (w == y_stride);

    while ((int)cinfo->output_scanline < h) {
        const int y_start = (int)cinfo->output_scanline;
        const gboolean full_band = direct_y_ok && (y_start + mcu_h <= h);

        if (full_band) {
            for (int r = 0; r < mcu_h; ++r) {
                y_rows[r] = dst_y + (size_t)(y_start + r) * (size_t)w;
            }
        } else {
            for (int r = 0; r < mcu_h; ++r) {
                y_rows[r] = self->y_scratch + (size_t)r * (size_t)y_stride;
            }
        }

        const JDIMENSION got = jpeg_read_raw_data(cinfo, planes, (JDIMENSION)mcu_h);
        if (got == 0) {
            jpeg_abort_decompress(cinfo);
            return FALSE;
        }

        const int valid_rows = (y_start + mcu_h <= h) ? mcu_h : (h - y_start);

        if (!full_band) {
            for (int r = 0; r < valid_rows; ++r) {
                memcpy(dst_y + (size_t)(y_start + r) * (size_t)w, y_rows[r], (size_t)w);
            }
        }

        if (!gray_only) {
            const int uv_y_base = y_start / 2;
            const int uv_rows_out = valid_rows / 2;
            if (v0 == 1) {
                // YUV 4:2:2: 8 chroma rows per MCU band -> average pairs into 4 NV12 UV rows.
                for (int r = 0; r < uv_rows_out; ++r) {
                    const uint8_t* u0 = u_rows[2 * r];
                    const uint8_t* u1 = u_rows[2 * r + 1];
                    const uint8_t* v0p = v_rows[2 * r];
                    const uint8_t* v1p = v_rows[2 * r + 1];
                    uint8_t* uv = dst_uv + (size_t)(uv_y_base + r) * (size_t)w;
                    for (int x = 0; x < half_w; ++x) {
                        uv[2 * x] = (uint8_t)(((unsigned)u0[x] + (unsigned)u1[x] + 1U) >> 1);
                        uv[2 * x + 1] = (uint8_t)(((unsigned)v0p[x] + (unsigned)v1p[x] + 1U) >> 1);
                    }
                }
            } else {
                // YUV 4:2:0: 8 chroma rows per 16-row MCU band -> direct interleave.
                for (int r = 0; r < uv_rows_out; ++r) {
                    const uint8_t* u0 = u_rows[r];
                    const uint8_t* v0p = v_rows[r];
                    uint8_t* uv = dst_uv + (size_t)(uv_y_base + r) * (size_t)w;
                    for (int x = 0; x < half_w; ++x) {
                        uv[2 * x] = u0[x];
                        uv[2 * x + 1] = v0p[x];
                    }
                }
            }
        }
    }

    if (gray_only) {
        memset(dst_uv, 128, (size_t)w * (size_t)(h / 2));
    }

    jpeg_finish_decompress(cinfo);
    return TRUE;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static gboolean decode_pixels_inner_locked(GstMppJpegDec* self, gint target_fmt, int w, int h, uint8_t* dst,
                                           gboolean gray_only) {
    struct jpeg_decompress_struct* cinfo = &self->cinfo;

    if (target_fmt == MPP_FMT_NV12) {
        const gboolean can_raw_yuv =
            (cinfo->num_components == 3) && (cinfo->jpeg_color_space == JCS_YCbCr) && ((w & 1) == 0) &&
            ((h & 1) == 0) && (cinfo->comp_info[0].h_samp_factor == 2) &&
            (cinfo->comp_info[0].v_samp_factor == 1 || cinfo->comp_info[0].v_samp_factor == 2) &&
            (cinfo->comp_info[1].h_samp_factor == 1 && cinfo->comp_info[1].v_samp_factor == 1) &&
            (cinfo->comp_info[2].h_samp_factor == 1 && cinfo->comp_info[2].v_samp_factor == 1);

        if (can_raw_yuv) {
            return decode_nv12_raw_locked(self, w, h, dst, gray_only);
        }

        // Generic fallback for grayscale or 4:4:4 JPEG -> RGB24 -> NV12.
        if (!ensure_buffer(&self->rgb_scratch, &self->rgb_scratch_cap, (size_t)w * (size_t)h * 3U)) {
            jpeg_abort_decompress(cinfo);
            return FALSE;
        }
        cinfo->raw_data_out = FALSE;
        cinfo->out_color_space = JCS_RGB;
        cinfo->dct_method = self->fast_dct ? JDCT_IFAST : JDCT_ISLOW;
        jpeg_start_decompress(cinfo);
        while ((int)cinfo->output_scanline < h) {
            JSAMPROW row = self->rgb_scratch + (size_t)cinfo->output_scanline * (size_t)w * 3U;
            if (jpeg_read_scanlines(cinfo, &row, 1) == 0) {
                jpeg_abort_decompress(cinfo);
                return FALSE;
            }
        }
        jpeg_finish_decompress(cinfo);
        rgb24_to_nv12_fallback(self->rgb_scratch, w, h, dst, gray_only);
        return TRUE;
    }

    // RGB or BGR packed 24-bit output.
    cinfo->raw_data_out = FALSE;
    cinfo->dct_method = self->fast_dct ? JDCT_IFAST : JDCT_ISLOW;
    gboolean need_swap_rb = FALSE;
    if (target_fmt == MPP_FMT_BGR) {
#ifdef JCS_EXTENSIONS
        cinfo->out_color_space = JCS_EXT_BGR;
#else
        cinfo->out_color_space = JCS_RGB;
        need_swap_rb = TRUE;
#endif
    } else {
        cinfo->out_color_space = JCS_RGB;
    }

    jpeg_start_decompress(cinfo);
    while ((int)cinfo->output_scanline < h) {
        JSAMPROW row = dst + (size_t)cinfo->output_scanline * (size_t)w * 3U;
        if (jpeg_read_scanlines(cinfo, &row, 1) == 0) {
            jpeg_abort_decompress(cinfo);
            return FALSE;
        }
        if (need_swap_rb) {
            for (int x = 0; x < w; ++x) {
                const uint8_t tmp = row[3 * x];
                row[3 * x] = row[3 * x + 2];
                row[3 * x + 2] = tmp;
            }
        }
    }
    jpeg_finish_decompress(cinfo);
    return TRUE;
}

static gboolean decode_pixels_locked(GstMppJpegDec* self, gint target_fmt, int w, int h, uint8_t* dst,
                                     gboolean gray_only) {
    struct jpeg_decompress_struct* volatile cinfo_v = &self->cinfo;
    if (setjmp(self->jerr.setjmp_buffer)) {
        jpeg_abort_decompress(cinfo_v);
        return FALSE;
    }
    return decode_pixels_inner_locked(self, target_fmt, w, h, dst, gray_only);
}

static GstFlowReturn gst_mpp_jpeg_dec_chain(GstPad* pad, GstObject* parent, GstBuffer* in_buf) {
    (void)pad;
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(parent);

    GstMapInfo in_map;
    if (!gst_buffer_map(in_buf, &in_map, GST_MAP_READ)) {
        GST_WARNING_OBJECT(self, "failed to map input JPEG buffer");
        gst_buffer_unref(in_buf);
        return GST_FLOW_OK;
    }

    if (in_map.size < 4) {
        GST_WARNING_OBJECT(self, "dropping tiny JPEG frame (%zu bytes)", in_map.size);
        gst_buffer_unmap(in_buf, &in_map);
        gst_buffer_unref(in_buf);
        return GST_FLOW_OK;
    }

    gint w = 0;
    gint h = 0;
    gint target_fmt = MPP_FMT_NV12;
    gint fps_n = 0;
    gint fps_d = 1;
    gboolean need_caps = FALSE;
    GstBuffer* out_buf = NULL;
    gboolean decode_ok = FALSE;

    g_mutex_lock(&self->lock);
    target_fmt = normalize_format(self->format, GST_ELEMENT(self));
    fps_n = self->fps_n;
    fps_d = self->fps_d;
    const gboolean gray_only = self->gray_only;

    if (!read_jpeg_header_locked(self, in_map.data, in_map.size, &w, &h)) {
        g_mutex_unlock(&self->lock);
        gst_buffer_unmap(in_buf, &in_map);
        gst_buffer_unref(in_buf);
        return GST_FLOW_OK;
    }

    if (w <= 0 || h <= 0 || w > 16384 || h > 16384 || (target_fmt == MPP_FMT_NV12 && ((w & 1) != 0 || (h & 1) != 0))) {
        GST_WARNING_OBJECT(self, "dropping unsupported JPEG dimensions %dx%d for format=%d", w, h, target_fmt);
        jpeg_abort_decompress(&self->cinfo);
        g_mutex_unlock(&self->lock);
        gst_buffer_unmap(in_buf, &in_map);
        gst_buffer_unref(in_buf);
        return GST_FLOW_OK;
    }

    const size_t out_size = (target_fmt == MPP_FMT_NV12) ? ((size_t)w * (size_t)h * 3U / 2U)
                                                         : ((size_t)w * (size_t)h * 3U);

    out_buf = gst_buffer_new_allocate(NULL, out_size, NULL);
    if (out_buf == NULL) {
        GST_ERROR_OBJECT(self, "failed to allocate output buffer (%zu bytes)", out_size);
        jpeg_abort_decompress(&self->cinfo);
        g_mutex_unlock(&self->lock);
        gst_buffer_unmap(in_buf, &in_map);
        gst_buffer_unref(in_buf);
        return GST_FLOW_ERROR;
    }

    GstMapInfo out_map;
    if (!gst_buffer_map(out_buf, &out_map, GST_MAP_WRITE)) {
        GST_ERROR_OBJECT(self, "failed to map output buffer");
        jpeg_abort_decompress(&self->cinfo);
        g_mutex_unlock(&self->lock);
        gst_buffer_unref(out_buf);
        gst_buffer_unmap(in_buf, &in_map);
        gst_buffer_unref(in_buf);
        return GST_FLOW_ERROR;
    }

    decode_ok = decode_pixels_locked(self, target_fmt, w, h, out_map.data, gray_only);
    if (self->jerr.frame_corrupt) {
        decode_ok = FALSE;
    }
    gst_buffer_unmap(out_buf, &out_map);

    if (decode_ok) {
        need_caps = (self->negotiated_width != w || self->negotiated_height != h ||
                     self->negotiated_format != target_fmt || self->negotiated_fps_n != fps_n ||
                     self->negotiated_fps_d != fps_d);
        if (need_caps) {
            self->negotiated_width = w;
            self->negotiated_height = h;
            self->negotiated_format = target_fmt;
            self->negotiated_fps_n = fps_n;
            self->negotiated_fps_d = fps_d;
        }
    }
    g_mutex_unlock(&self->lock);

    gst_buffer_unmap(in_buf, &in_map);

    if (!decode_ok) {
        gst_buffer_unref(out_buf);
        gst_buffer_unref(in_buf);
        return GST_FLOW_OK;
    }

    gst_buffer_copy_into(out_buf, in_buf, GST_BUFFER_COPY_TIMESTAMPS | GST_BUFFER_COPY_FLAGS, 0, -1);
    gst_buffer_unref(in_buf);

    if (need_caps) {
        GstCaps* out_caps = gst_caps_new_simple(
            "video/x-raw", "format", G_TYPE_STRING, format_to_gst_string(target_fmt), "width", G_TYPE_INT, w,
            "height", G_TYPE_INT, h, "framerate", GST_TYPE_FRACTION, fps_n, fps_d, NULL);
        const gboolean ok = gst_pad_set_caps(self->srcpad, out_caps);
        gst_caps_unref(out_caps);
        if (!ok) {
            GST_ERROR_OBJECT(self, "failed to negotiate downstream caps (%s %dx%d)", format_to_gst_string(target_fmt),
                             w, h);
            g_mutex_lock(&self->lock);
            self->negotiated_width = 0;
            self->negotiated_height = 0;
            g_mutex_unlock(&self->lock);
            gst_buffer_unref(out_buf);
            return GST_FLOW_NOT_NEGOTIATED;
        }
    }

    return gst_pad_push(self->srcpad, out_buf);
}

static gboolean gst_mpp_jpeg_dec_sink_event(GstPad* pad, GstObject* parent, GstEvent* event) {
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(parent);

    switch (GST_EVENT_TYPE(event)) {
        case GST_EVENT_CAPS: {
            GstCaps* caps = NULL;
            gst_event_parse_caps(event, &caps);
            gint cap_w = 0;
            gint cap_h = 0;
            gint cap_fn = 0;
            gint cap_fd = 1;
            gint target_fmt = MPP_FMT_NV12;
            gboolean push_early_caps = FALSE;

            if (caps != NULL && gst_caps_get_size(caps) > 0) {
                const GstStructure* s = gst_caps_get_structure(caps, 0);
                if (gst_structure_get_fraction(s, "framerate", &cap_fn, &cap_fd) && cap_fd > 0) {
                    g_mutex_lock(&self->lock);
                    self->fps_n = cap_fn;
                    self->fps_d = cap_fd;
                    g_mutex_unlock(&self->lock);
                }
                if (gst_structure_get_int(s, "width", &cap_w) && gst_structure_get_int(s, "height", &cap_h) &&
                    cap_w > 0 && cap_h > 0) {
                    g_mutex_lock(&self->lock);
                    target_fmt = normalize_format(self->format, NULL);
                    cap_fn = self->fps_n;
                    cap_fd = self->fps_d;
                    if (target_fmt != MPP_FMT_NV12 || (((cap_w & 1) == 0) && ((cap_h & 1) == 0))) {
                        self->negotiated_width = cap_w;
                        self->negotiated_height = cap_h;
                        self->negotiated_format = target_fmt;
                        self->negotiated_fps_n = cap_fn;
                        self->negotiated_fps_d = cap_fd;
                        push_early_caps = TRUE;
                    }
                    g_mutex_unlock(&self->lock);
                }
            }
            gst_event_unref(event);
            if (push_early_caps) {
                GstCaps* out_caps = gst_caps_new_simple(
                    "video/x-raw", "format", G_TYPE_STRING, format_to_gst_string(target_fmt), "width", G_TYPE_INT,
                    cap_w, "height", G_TYPE_INT, cap_h, "framerate", GST_TYPE_FRACTION, cap_fn, cap_fd, NULL);
                const gboolean ok = gst_pad_push_event(self->srcpad, gst_event_new_caps(out_caps));
                gst_caps_unref(out_caps);
                return ok;
            }
            return TRUE;
        }
        case GST_EVENT_FLUSH_STOP: {
            g_mutex_lock(&self->lock);
            self->negotiated_width = 0;
            self->negotiated_height = 0;
            g_mutex_unlock(&self->lock);
            return gst_pad_event_default(pad, parent, event);
        }
        default:
            return gst_pad_event_default(pad, parent, event);
    }
}

static gboolean gst_mpp_jpeg_dec_sink_query(GstPad* pad, GstObject* parent, GstQuery* query) {
    switch (GST_QUERY_TYPE(query)) {
        case GST_QUERY_CAPS: {
            GstCaps* filter = NULL;
            gst_query_parse_caps(query, &filter);
            GstCaps* templ = gst_pad_get_pad_template_caps(pad);
            GstCaps* res = (filter != NULL) ? gst_caps_intersect_full(filter, templ, GST_CAPS_INTERSECT_FIRST)
                                            : gst_caps_ref(templ);
            gst_caps_unref(templ);
            gst_query_set_caps_result(query, res);
            gst_caps_unref(res);
            return TRUE;
        }
        case GST_QUERY_ACCEPT_CAPS: {
            GstCaps* caps = NULL;
            gst_query_parse_accept_caps(query, &caps);
            GstCaps* templ = gst_pad_get_pad_template_caps(pad);
            const gboolean ok = (caps != NULL) && gst_caps_is_subset(caps, templ);
            gst_caps_unref(templ);
            gst_query_set_accept_caps_result(query, ok);
            return TRUE;
        }
        default:
            return gst_pad_query_default(pad, parent, query);
    }
}

static gboolean gst_mpp_jpeg_dec_src_query(GstPad* pad, GstObject* parent, GstQuery* query) {
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(parent);

    if (GST_QUERY_TYPE(query) == GST_QUERY_CAPS) {
        GstCaps* filter = NULL;
        gst_query_parse_caps(query, &filter);

        g_mutex_lock(&self->lock);
        const gint fmt = normalize_format(self->format, NULL);
        const gint w = self->negotiated_width;
        const gint h = self->negotiated_height;
        const gint fn = self->negotiated_fps_n;
        const gint fd = self->negotiated_fps_d;
        g_mutex_unlock(&self->lock);

        GstCaps* caps = NULL;
        if (w > 0 && h > 0) {
            caps = gst_caps_new_simple("video/x-raw", "format", G_TYPE_STRING, format_to_gst_string(fmt), "width",
                                       G_TYPE_INT, w, "height", G_TYPE_INT, h, "framerate", GST_TYPE_FRACTION, fn, fd,
                                       NULL);
        } else {
            caps = gst_caps_new_simple("video/x-raw", "format", G_TYPE_STRING, format_to_gst_string(fmt), NULL);
        }

        GstCaps* res = (filter != NULL) ? gst_caps_intersect_full(filter, caps, GST_CAPS_INTERSECT_FIRST)
                                        : gst_caps_ref(caps);
        gst_caps_unref(caps);
        gst_query_set_caps_result(query, res);
        gst_caps_unref(res);
        return TRUE;
    }

    return gst_pad_query_default(pad, parent, query);
}

static GstStateChangeReturn gst_mpp_jpeg_dec_change_state(GstElement* element, GstStateChange transition) {
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(element);
    GstStateChangeReturn ret = GST_ELEMENT_CLASS(gst_mpp_jpeg_dec_parent_class)->change_state(element, transition);

    if (transition == GST_STATE_CHANGE_PAUSED_TO_READY) {
        g_mutex_lock(&self->lock);
        self->negotiated_width = 0;
        self->negotiated_height = 0;
        self->negotiated_format = 0;
        self->negotiated_fps_n = 0;
        self->negotiated_fps_d = 1;
        self->fps_n = 0;
        self->fps_d = 1;
        g_mutex_unlock(&self->lock);
    }

    return ret;
}

static void gst_mpp_jpeg_dec_set_property(GObject* object, guint prop_id, const GValue* value, GParamSpec* pspec) {
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(object);
    switch (prop_id) {
        case PROP_FORMAT:
            g_mutex_lock(&self->lock);
            self->format = g_value_get_int(value);
            g_mutex_unlock(&self->lock);
            break;
        default:
            G_OBJECT_WARN_INVALID_PROPERTY_ID(object, prop_id, pspec);
            break;
    }
}

static void gst_mpp_jpeg_dec_get_property(GObject* object, guint prop_id, GValue* value, GParamSpec* pspec) {
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(object);
    switch (prop_id) {
        case PROP_FORMAT:
            g_mutex_lock(&self->lock);
            g_value_set_int(value, self->format);
            g_mutex_unlock(&self->lock);
            break;
        default:
            G_OBJECT_WARN_INVALID_PROPERTY_ID(object, prop_id, pspec);
            break;
    }
}

static void gst_mpp_jpeg_dec_finalize(GObject* object) {
    GstMppJpegDec* self = GST_MPP_JPEG_DEC(object);
    if (self->jpeg_initialized) {
        jpeg_destroy_decompress(&self->cinfo);
        self->jpeg_initialized = FALSE;
    }
    free(self->y_scratch);
    free(self->u_scratch);
    free(self->v_scratch);
    free(self->rgb_scratch);
    self->y_scratch = self->u_scratch = self->v_scratch = self->rgb_scratch = NULL;
    g_mutex_clear(&self->lock);
    G_OBJECT_CLASS(gst_mpp_jpeg_dec_parent_class)->finalize(object);
}

static void gst_mpp_jpeg_dec_class_init(GstMppJpegDecClass* klass) {
    GObjectClass* gobject_class = G_OBJECT_CLASS(klass);
    GstElementClass* element_class = GST_ELEMENT_CLASS(klass);

    gobject_class->set_property = gst_mpp_jpeg_dec_set_property;
    gobject_class->get_property = gst_mpp_jpeg_dec_get_property;
    gobject_class->finalize = gst_mpp_jpeg_dec_finalize;

    g_object_class_install_property(
        gobject_class, PROP_FORMAT,
        g_param_spec_int("format", "Format",
                         "Output GstVideoFormat enum value (23=NV12, 15=RGB, 16=BGR, 0=NV12)", 0, 255, MPP_FMT_NV12,
                         G_PARAM_READWRITE | G_PARAM_STATIC_STRINGS));

    gst_element_class_set_static_metadata(
        element_class, "libjpeg-turbo mppjpegdec shim", "Codec/Decoder/Image",
        "Drop-in mppjpegdec replacement using libjpeg-turbo for Rervision SCAM SDK on non-RK3588 platforms",
        "pure-uav");

    gst_element_class_add_static_pad_template(element_class, &sink_factory);
    gst_element_class_add_static_pad_template(element_class, &src_factory);

    element_class->change_state = gst_mpp_jpeg_dec_change_state;
}

static void gst_mpp_jpeg_dec_init(GstMppJpegDec* self) {
    g_mutex_init(&self->lock);
    self->format = MPP_FMT_NV12;
    self->gray_only = env_flag_enabled("PURE_MPP_GRAY_ONLY");
    self->fast_dct = env_flag_enabled("PURE_MPP_FAST_DCT");
    self->fps_n = 0;
    self->fps_d = 1;
    self->negotiated_width = 0;
    self->negotiated_height = 0;
    self->negotiated_format = 0;
    self->negotiated_fps_n = 0;
    self->negotiated_fps_d = 1;

    self->cinfo.err = jpeg_std_error(&self->jerr.pub);
    self->jerr.pub.error_exit = mpp_jpeg_error_exit;
    self->jerr.pub.output_message = mpp_jpeg_output_message;
    self->jerr.element = GST_ELEMENT(self);
    jpeg_create_decompress(&self->cinfo);
    self->jpeg_initialized = TRUE;

    self->sinkpad = gst_pad_new_from_static_template(&sink_factory, "sink");
    gst_pad_set_chain_function(self->sinkpad, GST_DEBUG_FUNCPTR(gst_mpp_jpeg_dec_chain));
    gst_pad_set_event_function(self->sinkpad, GST_DEBUG_FUNCPTR(gst_mpp_jpeg_dec_sink_event));
    gst_pad_set_query_function(self->sinkpad, GST_DEBUG_FUNCPTR(gst_mpp_jpeg_dec_sink_query));
    gst_element_add_pad(GST_ELEMENT(self), self->sinkpad);

    self->srcpad = gst_pad_new_from_static_template(&src_factory, "src");
    gst_pad_set_query_function(self->srcpad, GST_DEBUG_FUNCPTR(gst_mpp_jpeg_dec_src_query));
    gst_element_add_pad(GST_ELEMENT(self), self->srcpad);
}

static gboolean plugin_init(GstPlugin* plugin) {
    GST_DEBUG_CATEGORY_INIT(gst_mpp_jpeg_dec_debug, "mppjpegdec", 0, "libjpeg-turbo mppjpegdec adapter");
    return gst_element_register(plugin, "mppjpegdec", GST_RANK_PRIMARY, GST_TYPE_MPP_JPEG_DEC);
}

GST_PLUGIN_DEFINE(GST_VERSION_MAJOR, GST_VERSION_MINOR, mppjpegdec,
                  "libjpeg-turbo drop-in mppjpegdec adapter for Rervision SCAM SDK", plugin_init, "1.0.0", "MIT/X11",
                  "pure-uav", "https://github.com/pure-uav")
