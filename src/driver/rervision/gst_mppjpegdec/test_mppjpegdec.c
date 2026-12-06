#define _POSIX_C_SOURCE 200809L

#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>

#include <math.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <jpeglib.h>

static int64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

typedef struct {
    struct jpeg_error_mgr pub;
    jmp_buf setjmp_buffer;
} RefJpegErr;

static void ref_error_exit(j_common_ptr cinfo) {
    RefJpegErr* err = (RefJpegErr*)cinfo->err;
    longjmp(err->setjmp_buffer, 1);
}

static uint8_t* encode_synthetic_yuv422_jpeg(int w, int h, size_t* out_size) {
    uint8_t* volatile rgb = (uint8_t*)malloc((size_t)w * (size_t)h * 3U);
    if (!rgb) return NULL;

    // Left 160 px: 8x8 deterministic black/white barcode blocks (matching Rervision embedded area).
    // Right side: smooth colored gradient to validate Y and UV channels.
    for (int y = 0; y < h; ++y) {
        const int by = y / 8;
        for (int x = 0; x < w; ++x) {
            uint8_t* p = rgb + ((size_t)y * (size_t)w + (size_t)x) * 3U;
            if (x < 160) {
                const int bx = x / 8;
                const uint32_t bit = ((uint32_t)(bx * 17 + by * 31 + (bx ^ by)) & 1U);
                const uint8_t v = bit ? 248 : 8;
                p[0] = v;
                p[1] = v;
                p[2] = v;
            } else {
                p[0] = (uint8_t)((x * 255) / w);
                p[1] = (uint8_t)((y * 255) / h);
                p[2] = (uint8_t)(((x + y) * 127) / (w + h) + 64);
            }
        }
    }

    struct jpeg_compress_struct cinfo;
    RefJpegErr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = ref_error_exit;
    unsigned char* jpeg_buf = NULL;
    unsigned long jpeg_size = 0;

    if (setjmp(jerr.setjmp_buffer)) {
        jpeg_destroy_compress(&cinfo);
        free(rgb);
        free(jpeg_buf);
        return NULL;
    }

    jpeg_create_compress(&cinfo);
    jpeg_mem_dest(&cinfo, &jpeg_buf, &jpeg_size);
    cinfo.image_width = (JDIMENSION)w;
    cinfo.image_height = (JDIMENSION)h;
    cinfo.input_components = 3;
    cinfo.in_color_space = JCS_RGB;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, 95, TRUE);

    // Match camera YUV 4:2:2 subsampling: H=2,V=1 on Y and 1,1 on Cb/Cr.
    cinfo.comp_info[0].h_samp_factor = 2;
    cinfo.comp_info[0].v_samp_factor = 1;
    cinfo.comp_info[1].h_samp_factor = 1;
    cinfo.comp_info[1].v_samp_factor = 1;
    cinfo.comp_info[2].h_samp_factor = 1;
    cinfo.comp_info[2].v_samp_factor = 1;

    jpeg_start_compress(&cinfo, TRUE);
    while ((int)cinfo.next_scanline < h) {
        JSAMPROW row = rgb + (size_t)cinfo.next_scanline * (size_t)w * 3U;
        jpeg_write_scanlines(&cinfo, &row, 1);
    }
    jpeg_finish_compress(&cinfo);
    jpeg_destroy_compress(&cinfo);
    free(rgb);

    *out_size = (size_t)jpeg_size;
    return jpeg_buf;
}

static uint8_t* decode_reference(const uint8_t* jpeg, size_t jpeg_size, J_COLOR_SPACE cs, int* out_w, int* out_h) {
    struct jpeg_decompress_struct cinfo;
    RefJpegErr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = ref_error_exit;
    uint8_t* volatile out = NULL;

    if (setjmp(jerr.setjmp_buffer)) {
        jpeg_destroy_decompress(&cinfo);
        free(out);
        return NULL;
    }

    jpeg_create_decompress(&cinfo);
    jpeg_mem_src(&cinfo, jpeg, (unsigned long)jpeg_size);
    if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK) {
        jpeg_destroy_decompress(&cinfo);
        return NULL;
    }
    cinfo.out_color_space = cs;
    jpeg_start_decompress(&cinfo);
    const int w = (int)cinfo.output_width;
    const int h = (int)cinfo.output_height;
    const int comps = cinfo.output_components;
    out = (uint8_t*)malloc((size_t)w * (size_t)h * (size_t)comps);
    if (!out) {
        jpeg_destroy_decompress(&cinfo);
        return NULL;
    }
    while ((int)cinfo.output_scanline < h) {
        JSAMPROW row = out + (size_t)cinfo.output_scanline * (size_t)w * (size_t)comps;
        jpeg_read_scanlines(&cinfo, &row, 1);
    }
    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);
    *out_w = w;
    *out_h = h;
    return out;
}

static uint8_t* read_file_bytes(const char* path, size_t* out_size) {
    FILE* f = fopen(path, "rb");
    if (!f) return NULL;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return NULL;
    }
    long len = ftell(f);
    if (len <= 0) {
        fclose(f);
        return NULL;
    }
    rewind(f);
    uint8_t* buf = (uint8_t*)malloc((size_t)len);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    size_t got = fread(buf, 1, (size_t)len, f);
    fclose(f);
    if (got != (size_t)len) {
        free(buf);
        return NULL;
    }
    *out_size = (size_t)len;
    return buf;
}

typedef struct {
    GstElement* pipeline;
    GstAppSrc* appsrc;
    GstAppSink* appsink;
} TestPipeline;

static gboolean start_pipeline(int format_prop, TestPipeline* tp) {
    char desc[256];
    snprintf(desc, sizeof(desc),
             "appsrc name=mysrc ! jpegparse ! mppjpegdec format=%d ! "
             "queue max-size-buffers=8 max-size-bytes=0 max-size-time=0 ! appsink name=mysink",
             format_prop);

    GError* err = NULL;
    GstElement* pipe = gst_parse_launch(desc, &err);
    if (!pipe) {
        fprintf(stderr, "[FAIL] gst_parse_launch(%s): %s\n", desc, err ? err->message : "unknown");
        if (err) g_error_free(err);
        return FALSE;
    }
    if (err) {
        fprintf(stderr, "[WARN] gst_parse_launch(%s): %s\n", desc, err->message);
        g_error_free(err);
    }

    GstElement* src = gst_bin_get_by_name(GST_BIN(pipe), "mysrc");
    GstElement* sink = gst_bin_get_by_name(GST_BIN(pipe), "mysink");
    if (!src || !sink) {
        fprintf(stderr, "[FAIL] missing mysrc or mysink\n");
        if (src) gst_object_unref(src);
        if (sink) gst_object_unref(sink);
        gst_object_unref(pipe);
        return FALSE;
    }

    GstCaps* jpeg_caps = gst_caps_new_empty_simple("image/jpeg");
    g_object_set(G_OBJECT(src), "caps", jpeg_caps, "format", GST_FORMAT_TIME, "is-live", TRUE, NULL);
    gst_caps_unref(jpeg_caps);
    g_object_set(G_OBJECT(sink), "sync", FALSE, NULL);

    if (gst_element_set_state(pipe, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
        fprintf(stderr, "[FAIL] failed to set pipeline PLAYING (format=%d)\n", format_prop);
        gst_object_unref(src);
        gst_object_unref(sink);
        gst_object_unref(pipe);
        return FALSE;
    }

    tp->pipeline = pipe;
    tp->appsrc = GST_APP_SRC(src);
    tp->appsink = GST_APP_SINK(sink);
    return TRUE;
}

static void stop_pipeline(TestPipeline* tp) {
    if (!tp->pipeline) return;
    gst_app_src_end_of_stream(tp->appsrc);
    gst_element_set_state(tp->pipeline, GST_STATE_NULL);
    gst_object_unref(tp->appsrc);
    gst_object_unref(tp->appsink);
    gst_object_unref(tp->pipeline);
    memset(tp, 0, sizeof(*tp));
}

static gboolean push_jpeg_and_pull(TestPipeline* tp, const uint8_t* jpeg, size_t size, GstClockTime pts,
                                   uint8_t** out_copy, size_t* out_size, char* out_fmt, size_t fmt_cap,
                                   int* out_w, int* out_h) {
    GstBuffer* buf = gst_buffer_new_allocate(NULL, size, NULL);
    gst_buffer_fill(buf, 0, jpeg, size);
    GST_BUFFER_PTS(buf) = pts;
    GST_BUFFER_DURATION(buf) = gst_util_uint64_scale_int(1, GST_SECOND, 30);

    if (gst_app_src_push_buffer(tp->appsrc, buf) != GST_FLOW_OK) {
        fprintf(stderr, "[FAIL] gst_app_src_push_buffer failed\n");
        return FALSE;
    }

    GstSample* sample = gst_app_sink_try_pull_sample(tp->appsink, 2 * GST_SECOND);
    if (!sample) {
        fprintf(stderr, "[FAIL] timed out pulling sample from appsink\n");
        return FALSE;
    }

    GstCaps* caps = gst_sample_get_caps(sample);
    GstStructure* s = caps ? gst_caps_get_structure(caps, 0) : NULL;
    const char* fmt = s ? gst_structure_get_string(s, "format") : NULL;
    int w = 0;
    int h = 0;
    if (!s || !fmt || !gst_structure_get_int(s, "width", &w) || !gst_structure_get_int(s, "height", &h)) {
        fprintf(stderr, "[FAIL] invalid output caps\n");
        gst_sample_unref(sample);
        return FALSE;
    }

    GstBuffer* out_buf = gst_sample_get_buffer(sample);
    GstMapInfo map;
    if (!out_buf || !gst_buffer_map(out_buf, &map, GST_MAP_READ)) {
        fprintf(stderr, "[FAIL] failed to map output sample\n");
        gst_sample_unref(sample);
        return FALSE;
    }

    uint8_t* copy = (uint8_t*)malloc(map.size);
    memcpy(copy, map.data, map.size);
    *out_copy = copy;
    *out_size = map.size;
    snprintf(out_fmt, fmt_cap, "%s", fmt);
    *out_w = w;
    *out_h = h;

    gst_buffer_unmap(out_buf, &map);
    gst_sample_unref(sample);
    return TRUE;
}

static int verify_barcode_bits(const uint8_t* y_plane, int w, int h, const uint8_t* ref_y) {
    const int bar_h = h < 768 ? h : 768;
    const int cells_x = 160 / 8;
    const int cells_y = bar_h / 8;
    int bit_errors = 0;
    for (int cy = 0; cy < cells_y; ++cy) {
        for (int cx = 0; cx < cells_x; ++cx) {
            int sum_got = 0;
            int sum_ref = 0;
            // Sample interior 4x4 of each 8x8 barcode cell.
            for (int dy = 2; dy < 6; ++dy) {
                for (int dx = 2; dx < 6; ++dx) {
                    const size_t idx = (size_t)(cy * 8 + dy) * (size_t)w + (size_t)(cx * 8 + dx);
                    sum_got += y_plane[idx];
                    sum_ref += ref_y[idx];
                }
            }
            if ((sum_got >= 128 * 16) != (sum_ref >= 128 * 16)) {
                ++bit_errors;
            }
        }
    }
    return bit_errors;
}

static int run_all_checks(const uint8_t* jpeg, size_t jpeg_size, int bench_iters) {
    int ref_w = 0, ref_h = 0;
    uint8_t* ref_ycbcr = decode_reference(jpeg, jpeg_size, JCS_YCbCr, &ref_w, &ref_h);
    uint8_t* ref_rgb = decode_reference(jpeg, jpeg_size, JCS_RGB, &ref_w, &ref_h);
    if (!ref_ycbcr || !ref_rgb) {
        fprintf(stderr, "[FAIL] reference libjpeg decode failed\n");
        free(ref_ycbcr);
        free(ref_rgb);
        return 1;
    }

    uint8_t* ref_y = (uint8_t*)malloc((size_t)ref_w * (size_t)ref_h);
    for (size_t i = 0; i < (size_t)ref_w * (size_t)ref_h; ++i) {
        ref_y[i] = ref_ycbcr[3 * i];
    }

    // 1. NV12 (format=23) + corrupt-frame recovery.
    unsetenv("PURE_MPP_GRAY_ONLY");
    TestPipeline tp = {0};
    if (!start_pipeline(23, &tp)) {
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }

    uint8_t* nv12 = NULL;
    size_t nv12_size = 0;
    char fmt[16] = {0};
    int w = 0, h = 0;
    if (!push_jpeg_and_pull(&tp, jpeg, jpeg_size, 0, &nv12, &nv12_size, fmt, sizeof(fmt), &w, &h)) {
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }

    const size_t expected_nv12 = (size_t)ref_w * (size_t)ref_h * 3U / 2U;
    if (strcmp(fmt, "NV12") != 0 || w != ref_w || h != ref_h || nv12_size != expected_nv12) {
        fprintf(stderr, "[FAIL] NV12 contract mismatch: fmt=%s %dx%d size=%zu (expected NV12 %dx%d %zu)\n", fmt, w,
                h, nv12_size, ref_w, ref_h, expected_nv12);
        free(nv12);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }

    double sum_abs_y = 0.0;
    for (size_t i = 0; i < (size_t)w * (size_t)h; ++i) {
        sum_abs_y += fabs((double)nv12[i] - (double)ref_y[i]);
    }
    const double mae_y = sum_abs_y / (double)((size_t)w * (size_t)h);

    double sum_abs_uv = 0.0;
    const uint8_t* nv12_uv = nv12 + (size_t)w * (size_t)h;
    for (int y = 0; y < h / 2; ++y) {
        for (int x = 0; x < w / 2; ++x) {
            const size_t p00 = ((size_t)(2 * y) * (size_t)w + (size_t)(2 * x)) * 3U;
            const size_t p01 = ((size_t)(2 * y) * (size_t)w + (size_t)(2 * x + 1)) * 3U;
            const size_t p10 = ((size_t)(2 * y + 1) * (size_t)w + (size_t)(2 * x)) * 3U;
            const size_t p11 = ((size_t)(2 * y + 1) * (size_t)w + (size_t)(2 * x + 1)) * 3U;
            const double ref_u =
                0.25 * (ref_ycbcr[p00 + 1] + ref_ycbcr[p01 + 1] + ref_ycbcr[p10 + 1] + ref_ycbcr[p11 + 1]);
            const double ref_v =
                0.25 * (ref_ycbcr[p00 + 2] + ref_ycbcr[p01 + 2] + ref_ycbcr[p10 + 2] + ref_ycbcr[p11 + 2]);
            const size_t uv_idx = ((size_t)y * (size_t)(w / 2) + (size_t)x) * 2U;
            sum_abs_uv += fabs((double)nv12_uv[uv_idx] - ref_u);
            sum_abs_uv += fabs((double)nv12_uv[uv_idx + 1] - ref_v);
        }
    }
    const double mae_uv = sum_abs_uv / (double)((size_t)(w / 2) * (size_t)(h / 2) * 2U);
    const int barcode_errs = verify_barcode_bits(nv12, w, h, ref_y);

    printf("[PASS] NV12 %dx%d (%zu bytes): Y MAE=%.3f, UV MAE=%.3f, barcode_bit_errors=%d\n", w, h, nv12_size,
           mae_y, mae_uv, barcode_errs);
    if (mae_y >= 1.0 || mae_uv >= 3.0 || barcode_errs != 0) {
        fprintf(stderr, "[FAIL] NV12 accuracy check failed\n");
        free(nv12);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }

    // Corrupt frame recovery: push a framed SOI..EOI JPEG with corrupt entropy data so jpegparse
    // forwards it to mppjpegdec, triggering libjpeg error recovery without crashing the pipeline.
    static const uint8_t bad_jpg[] = {
        0xFF, 0xD8, 0xFF, 0xC0, 0x00, 0x11, 0x08, 0x00, 0x10, 0x00, 0x10, 0x03, 0x01, 0x21, 0x00, 0x02, 0x11, 0x01,
        0x03, 0x11, 0x01, 0xFF, 0xDA, 0x00, 0x0C, 0x03, 0x01, 0x00, 0x02, 0x11, 0x03, 0x11, 0x00, 0x3F, 0x00, 0xDE,
        0xAD, 0xBE, 0xEF, 0xFF, 0xD9,
    };
    GstBuffer* bad = gst_buffer_new_allocate(NULL, sizeof(bad_jpg), NULL);
    gst_buffer_fill(bad, 0, bad_jpg, sizeof(bad_jpg));
    GST_BUFFER_PTS(bad) = gst_util_uint64_scale_int(1, GST_SECOND, 30);
    gst_app_src_push_buffer(tp.appsrc, bad);

    uint8_t* nv12_after = NULL;
    size_t nv12_after_size = 0;
    if (!push_jpeg_and_pull(&tp, jpeg, jpeg_size, gst_util_uint64_scale_int(2, GST_SECOND, 30), &nv12_after,
                            &nv12_after_size, fmt, sizeof(fmt), &w, &h) ||
        nv12_after_size != expected_nv12 || memcmp(nv12, nv12_after, expected_nv12) != 0) {
        fprintf(stderr, "[FAIL] corrupt frame recovery failed\n");
        free(nv12);
        free(nv12_after);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    printf("[PASS] corrupt JPEG frame recovery\n");
    free(nv12_after);

    if (bench_iters > 0) {
        const int64_t t0 = now_ns();
        for (int i = 0; i < bench_iters; ++i) {
            GstBuffer* buf = gst_buffer_new_allocate(NULL, jpeg_size, NULL);
            gst_buffer_fill(buf, 0, jpeg, jpeg_size);
            GST_BUFFER_PTS(buf) = gst_util_uint64_scale_int(i + 3, GST_SECOND, 30);
            if (gst_app_src_push_buffer(tp.appsrc, buf) != GST_FLOW_OK) {
                fprintf(stderr, "[FAIL] bench push failed at %d\n", i);
                free(nv12);
                stop_pipeline(&tp);
                free(ref_ycbcr);
                free(ref_rgb);
                free(ref_y);
                return 1;
            }
            GstSample* s = gst_app_sink_try_pull_sample(tp.appsink, 2 * GST_SECOND);
            if (!s) {
                fprintf(stderr, "[FAIL] bench pull timeout at %d\n", i);
                free(nv12);
                stop_pipeline(&tp);
                free(ref_ycbcr);
                free(ref_rgb);
                free(ref_y);
                return 1;
            }
            gst_sample_unref(s);
        }
        const double sec = (double)(now_ns() - t0) * 1e-9;
        printf("[BENCH] NV12 %dx%d x %d frames: %.2f ms/frame (%.1f fps)\n", w, h, bench_iters,
               (sec * 1000.0) / bench_iters, bench_iters / sec);
    }
    stop_pipeline(&tp);

    // 2. RGB (format=15)
    if (!start_pipeline(15, &tp)) {
        free(nv12);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    uint8_t* rgb_got = NULL;
    size_t rgb_size = 0;
    if (!push_jpeg_and_pull(&tp, jpeg, jpeg_size, 0, &rgb_got, &rgb_size, fmt, sizeof(fmt), &w, &h)) {
        free(nv12);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    const size_t expected_rgb = (size_t)ref_w * (size_t)ref_h * 3U;
    if (strcmp(fmt, "RGB") != 0 || w != ref_w || h != ref_h || rgb_size != expected_rgb ||
        memcmp(rgb_got, ref_rgb, expected_rgb) != 0) {
        fprintf(stderr, "[FAIL] RGB format=15 mismatch\n");
        free(rgb_got);
        free(nv12);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    printf("[PASS] RGB format=15 %dx%d (%zu bytes): bit-exact with reference libjpeg\n", w, h, rgb_size);
    stop_pipeline(&tp);

    // 3. BGR (format=16)
    if (!start_pipeline(16, &tp)) {
        free(rgb_got);
        free(nv12);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    uint8_t* bgr_got = NULL;
    size_t bgr_size = 0;
    if (!push_jpeg_and_pull(&tp, jpeg, jpeg_size, 0, &bgr_got, &bgr_size, fmt, sizeof(fmt), &w, &h)) {
        free(rgb_got);
        free(nv12);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    int rb_mismatch = 0;
    if (strcmp(fmt, "BGR") != 0 || bgr_size != expected_rgb) {
        rb_mismatch = 1;
    } else {
        for (size_t i = 0; i < (size_t)w * (size_t)h; ++i) {
            if (bgr_got[3 * i] != ref_rgb[3 * i + 2] || bgr_got[3 * i + 1] != ref_rgb[3 * i + 1] ||
                bgr_got[3 * i + 2] != ref_rgb[3 * i]) {
                rb_mismatch = 1;
                break;
            }
        }
    }
    free(bgr_got);
    free(rgb_got);
    stop_pipeline(&tp);
    if (rb_mismatch) {
        fprintf(stderr, "[FAIL] BGR format=16 mismatch\n");
        free(nv12);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    printf("[PASS] BGR format=16 %dx%d (%zu bytes): exact R/B swap\n", w, h, bgr_size);

    // 4. PURE_MPP_GRAY_ONLY=1 (Y plane identical, UV == 128)
    setenv("PURE_MPP_GRAY_ONLY", "1", 1);
    if (!start_pipeline(23, &tp)) {
        unsetenv("PURE_MPP_GRAY_ONLY");
        free(nv12);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    uint8_t* gray_nv12 = NULL;
    size_t gray_size = 0;
    if (!push_jpeg_and_pull(&tp, jpeg, jpeg_size, 0, &gray_nv12, &gray_size, fmt, sizeof(fmt), &w, &h)) {
        unsetenv("PURE_MPP_GRAY_ONLY");
        free(nv12);
        stop_pipeline(&tp);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    if (bench_iters > 0) {
        const int64_t t0 = now_ns();
        for (int i = 0; i < bench_iters; ++i) {
            GstBuffer* buf = gst_buffer_new_allocate(NULL, jpeg_size, NULL);
            gst_buffer_fill(buf, 0, jpeg, jpeg_size);
            GST_BUFFER_PTS(buf) = gst_util_uint64_scale_int(i + 1, GST_SECOND, 30);
            if (gst_app_src_push_buffer(tp.appsrc, buf) != GST_FLOW_OK) {
                fprintf(stderr, "[FAIL] gray bench push failed at %d\n", i);
                unsetenv("PURE_MPP_GRAY_ONLY");
                free(gray_nv12);
                free(nv12);
                stop_pipeline(&tp);
                free(ref_ycbcr);
                free(ref_rgb);
                free(ref_y);
                return 1;
            }
            GstSample* s = gst_app_sink_try_pull_sample(tp.appsink, 2 * GST_SECOND);
            if (!s) {
                fprintf(stderr, "[FAIL] gray bench pull timeout at %d\n", i);
                unsetenv("PURE_MPP_GRAY_ONLY");
                free(gray_nv12);
                free(nv12);
                stop_pipeline(&tp);
                free(ref_ycbcr);
                free(ref_rgb);
                free(ref_y);
                return 1;
            }
            gst_sample_unref(s);
        }
        const double sec = (double)(now_ns() - t0) * 1e-9;
        printf("[BENCH] NV12(GRAY_ONLY) %dx%d x %d frames: %.2f ms/frame (%.1f fps)\n", w, h, bench_iters,
               (sec * 1000.0) / bench_iters, bench_iters / sec);
    }
    unsetenv("PURE_MPP_GRAY_ONLY");
    stop_pipeline(&tp);

    const size_t y_bytes = (size_t)w * (size_t)h;
    const size_t uv_bytes = y_bytes / 2U;
    int uv_bad = 0;
    for (size_t i = 0; i < uv_bytes; ++i) {
        if (gray_nv12[y_bytes + i] != 128) {
            uv_bad = 1;
            break;
        }
    }
    if (gray_size != expected_nv12 || memcmp(gray_nv12, nv12, y_bytes) != 0 || uv_bad) {
        fprintf(stderr, "[FAIL] PURE_MPP_GRAY_ONLY=1 check failed\n");
        free(gray_nv12);
        free(nv12);
        free(ref_ycbcr);
        free(ref_rgb);
        free(ref_y);
        return 1;
    }
    printf("[PASS] PURE_MPP_GRAY_ONLY=1: Y identical, UV=128\n");

    free(gray_nv12);
    free(nv12);
    free(ref_ycbcr);
    free(ref_rgb);
    free(ref_y);
    return 0;
}

int main(int argc, char** argv) {
    const char* jpeg_path = NULL;
    int bench_iters = 0;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--plugin-dir") == 0 && i + 1 < argc) {
            setenv("GST_PLUGIN_PATH", argv[++i], 1);
        } else if (strcmp(argv[i], "--bench") == 0 && i + 1 < argc) {
            bench_iters = atoi(argv[++i]);
        } else if (!jpeg_path) {
            jpeg_path = argv[i];
        } else {
            bench_iters = atoi(argv[i]);
        }
    }
    if (jpeg_path && bench_iters <= 0) {
        bench_iters = 120;
    }

    gst_init(&argc, &argv);

    GstElementFactory* factory = gst_element_factory_find("mppjpegdec");
    if (!factory) {
        fprintf(stderr, "[FAIL] GStreamer cannot find 'mppjpegdec' element (set GST_PLUGIN_PATH or --plugin-dir)\n");
        return 1;
    }
    gst_object_unref(factory);

    size_t jpeg_size = 0;
    uint8_t* jpeg = jpeg_path ? read_file_bytes(jpeg_path, &jpeg_size) : encode_synthetic_yuv422_jpeg(640, 480, &jpeg_size);
    if (!jpeg) {
        fprintf(stderr, "[FAIL] unable to prepare input JPEG\n");
        return 1;
    }

    const int rc = run_all_checks(jpeg, jpeg_size, bench_iters);
    free(jpeg);
    return rc;
}
