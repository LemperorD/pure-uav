// Buffer-only kernels: no FP64, images/samplers, subgroups or float atomics.
// A 64-lane workgroup tracks one point with 768 bytes of local reduction memory,
// fitting the PowerVR BXM device's 4 KiB limit. GPL-3.0-or-later.
#pragma once

namespace ov_core {
static const char opencl_klt_source[] = R"CLC(
#define LANES 64
#define SAMPLES 4

inline int reflect101(int x, int n) {
    if (n <= 1) return 0;
    int period = 2 * (n - 1);
    x = x % period;
    if (x < 0) x += period;
    return x < n ? x : period - x;
}
inline float pixel(__global const uchar *p, int step, int offset, int rows, int cols, int x, int y) {
    return p[offset + reflect101(y, rows) * step + reflect101(x, cols)];
}
inline float sample(__global const uchar *p, int step, int offset, int rows, int cols, float2 pt) {
    int x = (int)floor(pt.x), y = (int)floor(pt.y);
    float a = pt.x - x, b = pt.y - y;
    return mix(mix(pixel(p, step, offset, rows, cols, x, y),
                   pixel(p, step, offset, rows, cols, x+1, y), a),
               mix(pixel(p, step, offset, rows, cols, x, y+1),
                   pixel(p, step, offset, rows, cols, x+1, y+1), a), b);
}
inline float2 grad_pixel(__global const uchar *p, int step, int offset, int rows, int cols, int x, int y) {
    // CPU buildOpticalFlowPyramid pads derivative images with BORDER_CONSTANT.
    if (x < 0 || y < 0 || x >= cols || y >= rows) return (float2)(0.0f);
    return *(__global const float2 *)(p + offset + y * step + x * 8);
}
inline float2 grad_sample(__global const uchar *p, int step, int offset, int rows, int cols, float2 pt) {
    int x = (int)floor(pt.x), y = (int)floor(pt.y);
    float a = pt.x - x, b = pt.y - y;
    return mix(mix(grad_pixel(p, step, offset, rows, cols, x, y),
                   grad_pixel(p, step, offset, rows, cols, x+1, y), a),
               mix(grad_pixel(p, step, offset, rows, cols, x, y+1),
                   grad_pixel(p, step, offset, rows, cols, x+1, y+1), a), b);
}
inline int gauss_weight(int d) { return d == 0 ? 6 : (abs(d) == 1 ? 4 : 1); }

__kernel void pyramid_down(__global const uchar *src, int ss, int so, int sr, int sc,
                           __global uchar *dst, int ds, int d_o, int dr, int dc) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= dc || y >= dr) return;
    int value = 0;
    for (int j = -2; j <= 2; ++j)
        for (int i = -2; i <= 2; ++i)
            value += gauss_weight(i) * gauss_weight(j) *
                     (int)pixel(src, ss, so, sr, sc, 2*x+i, 2*y+j);
    dst[d_o + y*ds + x] = (uchar)((value + 128) >> 8);
}

__kernel void scharr(__global const uchar *src, int ss, int so, int sr, int sc,
                     __global uchar *dst, int ds, int d_o) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= sc || y >= sr) return;
    float dx = 3.0f * (pixel(src,ss,so,sr,sc,x+1,y-1) - pixel(src,ss,so,sr,sc,x-1,y-1))
             + 10.0f * (pixel(src,ss,so,sr,sc,x+1,y) - pixel(src,ss,so,sr,sc,x-1,y))
             + 3.0f * (pixel(src,ss,so,sr,sc,x+1,y+1) - pixel(src,ss,so,sr,sc,x-1,y+1));
    float dy = 3.0f * (pixel(src,ss,so,sr,sc,x-1,y+1) - pixel(src,ss,so,sr,sc,x-1,y-1))
             + 10.0f * (pixel(src,ss,so,sr,sc,x,y+1) - pixel(src,ss,so,sr,sc,x,y-1))
             + 3.0f * (pixel(src,ss,so,sr,sc,x+1,y+1) - pixel(src,ss,so,sr,sc,x+1,y-1));
    *(__global float2 *)(dst + d_o + y*ds + x*8) = (float2)(dx,dy) * (1.0f/32.0f);
}

// points and result contain full-resolution coordinates at every level. This
// explicitly consumes the gyro-provided initial guess, without OpenCV's 4.5.x
// OpenCL initial-flow dispatch. Each lane caches up to four reference pixels.
__attribute__((reqd_work_group_size(LANES, 1, 1)))
__kernel void sparse_lk(__global const uchar *src, int ss, int so, int sr, int sc,
                       __global const uchar *dst, int ds, int d_o,
                       __global const uchar *grad, int gs, int go,
                       __global const float2 *points, __global float2 *result,
                       __global uchar *status, int ww, int wh, int level,
                       int iterations, float epsilon) {
    int point = get_group_id(0), lane = get_local_id(0);
    if (!status[point]) return;
    float scale = 1.0f / (float)(1 << level);
    float2 halfwin = (float2)((ww-1)*0.5f, (wh-1)*0.5f);
    float2 p = points[point]*scale - halfwin;
    float2 q = result[point]*scale - halfwin;
    if (!all(isfinite(p)) || !all(isfinite(q)) ||
        p.x < -ww || p.y < -wh || p.x >= sc || p.y >= sr) {
        if (lane == 0 && level == 0) status[point] = 0;
        return;
    }
    float ref[SAMPLES], gx[SAMPLES], gy[SAMPLES];
    float a11=0.0f, a12=0.0f, a22=0.0f;
    for (int j=0; j<SAMPLES; ++j) {
        int index = lane + j*LANES;
        ref[j]=gx[j]=gy[j]=0.0f;
        if (index < ww*wh) {
            float2 uv = p + (float2)(index%ww, index/ww);
            ref[j] = sample(src,ss,so,sr,sc,uv);
            float2 g = grad_sample(grad,gs,go,sr,sc,uv);
            gx[j]=g.x; gy[j]=g.y;
            a11+=g.x*g.x; a12+=g.x*g.y; a22+=g.y*g.y;
        }
    }
    __local float sums[3*LANES];
    sums[lane]=a11; sums[LANES+lane]=a12; sums[2*LANES+lane]=a22;
    barrier(CLK_LOCAL_MEM_FENCE);
    for (int d=LANES/2; d>0; d/=2) {
        if (lane<d) {
            sums[lane]+=sums[lane+d];
            sums[LANES+lane]+=sums[LANES+lane+d];
            sums[2*LANES+lane]+=sums[2*LANES+lane+d];
        }
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    // Normalize Scharr/32 derivatives to the CPU LK min-eigenvalue scale.
    a11=sums[0]*(1.0f/1024.0f);
    a12=sums[LANES]*(1.0f/1024.0f);
    a22=sums[2*LANES]*(1.0f/1024.0f);
    float det=a11*a22-a12*a12;
    float mineig=(a11+a22-sqrt((a11-a22)*(a11-a22)+4.0f*a12*a12))/(2.0f*ww*wh);
    if (!isfinite(det) || det < 1.1920929e-7f || mineig < 1.0e-4f) {
        if (lane == 0 && level == 0) status[point] = 0;
        return;
    }
    // All lanes must finish reading the tensor before its scratch is reused.
    barrier(CLK_LOCAL_MEM_FENCE);
    float2 last_delta=(float2)(0.0f);
    for (int iter=0; iter<iterations; ++iter) {
        if (!all(isfinite(q)) || q.x < -ww || q.y < -wh || q.x >= sc || q.y >= sr) {
            if (lane == 0 && level == 0) status[point] = 0;
            break;
        }
        float b1=0.0f, b2=0.0f;
        for (int j=0; j<SAMPLES; ++j) {
            int index=lane+j*LANES;
            if (index<ww*wh) {
                float diff=sample(dst,ds,d_o,sr,sc,q+(float2)(index%ww,index/ww))-ref[j];
                b1+=diff*gx[j]; b2+=diff*gy[j];
            }
        }
        sums[lane]=b1; sums[LANES+lane]=b2;
        barrier(CLK_LOCAL_MEM_FENCE);
        for (int d=LANES/2; d>0; d/=2) {
            if (lane<d) {
                sums[lane]+=sums[lane+d];
                sums[LANES+lane]+=sums[LANES+lane+d];
            }
            barrier(CLK_LOCAL_MEM_FENCE);
        }
        b1=sums[0]*(1.0f/1024.0f); b2=sums[LANES]*(1.0f/1024.0f);
        float2 delta=(float2)(a12*b2-a22*b1,a12*b1-a11*b2)/det;
        barrier(CLK_LOCAL_MEM_FENCE);
        if (!all(isfinite(delta))) {
            if (lane == 0 && level == 0) status[point] = 0;
            break;
        }
        q+=delta;
        if (dot(delta,delta)<=epsilon*epsilon) break;
        if (iter>0 && fabs(delta.x+last_delta.x)<0.01f && fabs(delta.y+last_delta.y)<0.01f) {
            q-=delta*0.5f;
            break;
        }
        last_delta=delta;
    }
    if (lane==0) result[point]=(q+halfwin)/scale;
}

__kernel void seed_reverse(__global const float2 *forward, __global const uchar *valid,
                           __global float2 *backward, __global uchar *back_valid,
                           int count, int rows, int cols) {
    int i=get_global_id(0);
    if (i>=count) return;
    float2 p=forward[i];
    backward[i]=p;
    back_valid[i]=valid[i] && all(isfinite(p)) && p.x>=0.0f && p.y>=0.0f && p.x<cols && p.y<rows;
}
__kernel void check_reverse(__global const float2 *points, __global const float2 *forward,
                            __global const float2 *backward, __global uchar *valid,
                            __global const uchar *back_valid, int count, float threshold, float motion_factor) {
    int i=get_global_id(0);
    if (i>=count || !valid[i]) return;
    float limit=fmax(threshold,motion_factor*length(forward[i]-points[i]));
    valid[i]=back_valid[i] && length(backward[i]-points[i])<=limit;
}
)CLC";
} // namespace ov_core
