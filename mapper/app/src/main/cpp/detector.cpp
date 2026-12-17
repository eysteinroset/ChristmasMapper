// Bright-spot detector on a YUV_420_888 camera image.
//
// Blobs are found on the Y (luma) plane, so an LED is found whatever colour it
// shows. Colour is measured inside the blob and in a ring just outside it (the core
// clips to white when over-exposed, the halo keeps the colour), each as a saturation-
// weighted mean chroma; the more saturated of the two is returned as (Cr, Cb).
// Direct ByteBuffers: no copying.

#include <jni.h>
#include <cstdint>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {

struct Spot {
  float x, y, r, cr, cb, peak;
};

std::vector<uint8_t> mask;   // 1 = above threshold, 0 = below / visited
std::vector<int> stack;      // flood-fill work list (indices into mask)
std::vector<Spot> spots;

const int MIN_AREA = 2;      // luma pixels
const int MAX_AREA = 6000;   // bigger than this is a lamp or a wall, not an LED
const size_t MAX_SPOTS = 4000;

void detect(const uint8_t *y, int w, int h, int yStride,
            const uint8_t *u, const uint8_t *v, int cStride, int cPixStride,
            int threshold) {
  mask.assign((size_t)w * h, 0);
  for (int row = 0; row < h; row++) {
    const uint8_t *src = y + (size_t)row * yStride;
    uint8_t *m = mask.data() + (size_t)row * w;
    for (int x = 0; x < w; x++) m[x] = src[x] >= threshold;
  }

  spots.clear();
  for (int row = 0; row < h && spots.size() < MAX_SPOTS; row++) {
    for (int x = 0; x < w; x++) {
      int i = row * w + x;
      if (!mask[i]) continue;
      // Flood fill one blob (4-connected).
      stack.clear();
      stack.push_back(i);
      mask[i] = 0;
      double sx = 0, sy = 0;
      double iw = 0, icr = 0, icb = 0;   // interior chroma, saturation weighted
      int area = 0;
      int peak = 0;
      while (!stack.empty()) {
        int j = stack.back();
        stack.pop_back();
        int jx = j % w, jy = j / w;
        sx += jx; sy += jy; area++;
        peak = std::max(peak, (int)y[(size_t)jy * yStride + jx]);
        {
          size_t c = (size_t)(jy / 2) * cStride + (size_t)(jx / 2) * cPixStride;
          float cr = v[c], cb = u[c];
          float wgt = std::fabs(cr - 128) + std::fabs(cb - 128) + 1;
          icr += wgt * cr; icb += wgt * cb; iw += wgt;
        }
        if (area > MAX_AREA) {  // keep draining the blob so it is marked visited
          while (!stack.empty()) { mask[stack.back()] = 0; stack.pop_back(); }
        }
        auto push = [&](int k) { if (mask[k]) { mask[k] = 0; stack.push_back(k); } };
        if (jx > 0) push(j - 1);
        if (jx < w - 1) push(j + 1);
        if (jy > 0) push(j - w);
        if (jy < h - 1) push(j + w);
      }
      if (area < MIN_AREA || area > MAX_AREA) continue;
      float cx = (float)(sx / area + 0.5), cy = (float)(sy / area + 0.5);
      float r = std::sqrt((float)area / 3.14159f);
      // Colour: saturation-weighted mean chroma in a ring r+2..r+8 around the blob.
      float rIn = r + 2, rOut = r + 8;
      double wsum = 0, scr = 0, scb = 0;
      int x0 = std::max(0, (int)(cx - rOut)), x1 = std::min(w - 1, (int)(cx + rOut));
      int y0 = std::max(0, (int)(cy - rOut)), y1 = std::min(h - 1, (int)(cy + rOut));
      for (int py = y0; py <= y1; py += 2) {
        for (int px = x0; px <= x1; px += 2) {
          float dx = px - cx, dy = py - cy, d2 = dx * dx + dy * dy;
          if (d2 < rIn * rIn || d2 > rOut * rOut) continue;
          size_t c = (size_t)(py / 2) * cStride + (size_t)(px / 2) * cPixStride;
          float cr = v[c], cb = u[c];
          float wgt = std::fabs(cr - 128) + std::fabs(cb - 128) + 1;
          scr += wgt * cr; scb += wgt * cb; wsum += wgt;
        }
      }
      float rcr = wsum > 0 ? (float)(scr / wsum) : 128, rcb = wsum > 0 ? (float)(scb / wsum) : 128;
      float mcr = iw > 0 ? (float)(icr / iw) : 128, mcb = iw > 0 ? (float)(icb / iw) : 128;
      // Pick whichever measurement is more saturated.
      float ringSat = std::fabs(rcr - 128) + std::fabs(rcb - 128);
      float inSat = std::fabs(mcr - 128) + std::fabs(mcb - 128);
      if (ringSat > inSat) { mcr = rcr; mcb = rcb; }
      spots.push_back({cx, cy, r, mcr, mcb, (float)peak});
    }
  }
}

}  // namespace

extern "C" JNIEXPORT jfloatArray JNICALL
Java_no_mappedchristmas_mapper_Detector_detect(JNIEnv *env, jclass,
                                                jobject yBuf, jint w, jint h, jint yStride,
                                                jobject uBuf, jobject vBuf, jint cStride,
                                                jint cPixStride, jint threshold) {
  auto *y = static_cast<const uint8_t *>(env->GetDirectBufferAddress(yBuf));
  auto *u = static_cast<const uint8_t *>(env->GetDirectBufferAddress(uBuf));
  auto *v = static_cast<const uint8_t *>(env->GetDirectBufferAddress(vBuf));
  if (!y || !u || !v) return env->NewFloatArray(0);
  detect(y, w, h, yStride, u, v, cStride, cPixStride, threshold);

  jsize n = (jsize)spots.size() * 6;
  jfloatArray out = env->NewFloatArray(n);
  env->SetFloatArrayRegion(out, 0, n, reinterpret_cast<const jfloat *>(spots.data()));
  return out;
}
