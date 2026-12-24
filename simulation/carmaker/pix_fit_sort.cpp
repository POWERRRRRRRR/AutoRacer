// Return visible, back-to-front indices. Equal depths retain manifest order,
// including when a neighbouring set of spatial pages has been preloaded.
// Four high bits select the footprint/appearance class.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#ifdef __AVX512F__
#include <immintrin.h>
#endif

extern "C" int order_visible_soa(const float *v, int stride, const int *spans, int groups,
                             const float *ranges, const float *camera, uint32_t *out) {
  const float *p = camera, *b = camera + 3;
  uint32_t count[65536] = {};
  // Private to this render thread. Avoid reallocating sorting scratch per scan.
  thread_local std::vector<uint16_t> depths;
  thread_local std::vector<uint32_t> sorted;
  depths.clear();
  for (int group = 0; group < groups; ++group) {
    int begin = spans[3*group], end = spans[3*group + 1], level = spans[3*group + 2];
    auto band = ranges + 4*level;
    const float lo = band[0]*band[0], hi = band[3]*band[3];
    auto take = [&](int i, float d) {
      int k = 65535-std::min(65534,int(d < 100 ? d*560 : 56000+(d-100)*9));
      count[k]++;
      out[depths.size()] = uint32_t(i) | (uint32_t(level)<<28);
      depths.push_back(k);
    };
    int i = begin;
#ifdef __AVX512F__
    // SoA position buffers are contiguous and identical to the packed XYZ.
    const __m512 low = _mm512_set1_ps(lo), high = _mm512_set1_ps(hi);
    for (; i+16<=end; i+=16) {
      const __m512 x = _mm512_sub_ps(_mm512_loadu_ps(v+i),_mm512_set1_ps(p[0]));
      const __m512 y = _mm512_sub_ps(_mm512_loadu_ps(v+i+stride),_mm512_set1_ps(p[1]));
      const __m512 z = _mm512_sub_ps(_mm512_loadu_ps(v+i+2*stride),_mm512_set1_ps(p[2]));
      auto dot = [&](const float *q) {
        return x*_mm512_set1_ps(q[0])+y*_mm512_set1_ps(q[1])+z*_mm512_set1_ps(q[2]);
      };
      const __m512 d=dot(b+6), r=x*x+y*y+z*z;
      auto mask = _mm512_cmp_ps_mask(r,low,_CMP_GE_OQ) & _mm512_cmp_ps_mask(r,high,_CMP_LT_OQ) &
                  _mm512_cmp_ps_mask(d,_mm512_set1_ps(.22f),_CMP_GT_OQ);
      if (!mask) continue;
      mask &= _mm512_cmp_ps_mask(_mm512_abs_ps(dot(b)),d*_mm512_set1_ps(1.45f),_CMP_LE_OQ);
      mask &= _mm512_cmp_ps_mask(_mm512_abs_ps(dot(b+3)),d*_mm512_set1_ps(1.07f),_CMP_LE_OQ);
      if (!mask) continue;
      alignas(64) float ds[16];
      _mm512_store_ps(ds,d);
      for (;mask;mask&=mask-1) {
        int j = __builtin_ctz(mask);
        take(i+j,ds[j]);
      }
    }
#endif
    for (; i<end; ++i) {
      const float x=v[i]-p[0],y=v[i+stride]-p[1],z=v[i+2*stride]-p[2];
      const float d = x*b[6]+y*b[7]+z*b[8];
      if (d <= .22f || std::abs(x*b[0]+y*b[1]+z*b[2])>1.45f*d ||
          std::abs(x*b[3]+y*b[4]+z*b[5])>1.07f*d) continue;
      const float r = x*x+y*y+z*z;
      if (r < lo || r >= hi) continue;
      take(i,d);
    }
  }
  uint32_t total=0;
  for (auto &n : count) {
    auto m=n;
    n=total;
    total+=m;
  }
  sorted.resize(total);
  for (unsigned i=0; i<total; ++i) sorted[count[depths[i]]++]=out[i];
  std::copy(sorted.begin(),sorted.end(),out);
  return total;
}
