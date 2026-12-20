#include <rog_map/esdf_utils.hpp>

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace rog_map {
namespace {
constexpr double kInf = 1.0e20;
constexpr float kInfF = 1.0e12f;

inline void computeEDT1DFloat(const float * f, int n, float * d, int * v, float * z) noexcept
{
  if (n <= 0) {
    return;
  }

  int k = 0;
  v[0] = 0;
  z[0] = -kInfF;
  z[1] = kInfF;

  for (int q = 1; q < n; ++q) {
    const float fq = f[q];
    if (fq >= kInfF * 0.5f) {
      continue;
    }
    const float q_f = static_cast<float>(q);
    const float fq_plus_qq = fq + q_f * q_f;
    float s = 0.0f;
    while (true) {
      const int p = v[k];
      const float fp = f[p];
      if (fp >= kInfF * 0.5f) {
        if (k == 0) {
          v[0] = q;
          z[0] = -kInfF;
          z[1] = kInfF;
          goto next_q;
        }
        --k;
        continue;
      }
      const float p_f = static_cast<float>(p);
      s = (fq_plus_qq - (fp + p_f * p_f)) / (2.0f * static_cast<float>(q - p));
      if (s > z[k]) {
        break;
      }
      if (k == 0) {
        break;
      }
      --k;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kInfF;
  next_q:;
  }

  if (f[v[0]] >= kInfF * 0.5f) {
    std::fill(d, d + n, kInfF);
    return;
  }

  int kk = 0;
  for (int q = 0; q < n; ++q) {
    const float q_f = static_cast<float>(q);
    while (z[kk + 1] < q_f) {
      ++kk;
    }
    const int p = v[kk];
    const float diff = static_cast<float>(q - p);
    d[q] = diff * diff + f[p];
  }
}

inline void computeEDT1DNoAlloc(
  const std::vector<double> & f, std::vector<double> & d, std::vector<int> & v, std::vector<double> & z)
{
  const int n = static_cast<int>(f.size());
  std::fill(d.begin(), d.end(), kInf);
  if (n <= 0) {
    return;
  }

  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;

  for (int q = 1; q < n; ++q) {
    double s = 0.0;
    while (true) {
      const int p = v[static_cast<size_t>(k)];
      const double fq = f[static_cast<size_t>(q)];
      const double fp = f[static_cast<size_t>(p)];
      if (fq >= kInf && fp >= kInf) {
        s = kInf;
      } else {
        s = ((fq + static_cast<double>(q * q)) - (fp + static_cast<double>(p * p))) /
            (2.0 * static_cast<double>(q - p));
      }
      if (k <= 0 || s > z[static_cast<size_t>(k)]) {
        break;
      }
      --k;
    }
    ++k;
    v[static_cast<size_t>(k)] = q;
    z[static_cast<size_t>(k)] = s;
    z[static_cast<size_t>(k) + 1] = kInf;
  }

  int kk = 0;
  for (int q = 0; q < n; ++q) {
    while (z[static_cast<size_t>(kk) + 1] < static_cast<double>(q)) {
      ++kk;
    }
    const int p = v[static_cast<size_t>(kk)];
    d[static_cast<size_t>(q)] = static_cast<double>((q - p) * (q - p)) + f[static_cast<size_t>(p)];
  }
}
}  // namespace

void ESDFUtils::computeEDT1D(const std::vector<double> & f, std::vector<double> & d)
{
  const int n = static_cast<int>(f.size());
  d.assign(static_cast<size_t>(n), kInf);
  if (n <= 0) {
    return;
  }
  std::vector<int> v(static_cast<size_t>(n));
  std::vector<double> z(static_cast<size_t>(n) + 1);
  computeEDT1DNoAlloc(f, d, v, z);
}

void ESDFUtils::computeEDT2D(
  int width, int height, const std::vector<uint8_t> & mask, std::vector<double> & dist_sq_out)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("ESDFUtils::computeEDT2D: invalid width/height");
  }
  const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (mask.size() != expected) {
    throw std::invalid_argument("ESDFUtils::computeEDT2D: mask size mismatch");
  }

  std::vector<double> tmp(expected, kInf);

#ifdef _OPENMP
#pragma omp parallel
#endif
  {
    std::vector<double> f_row(static_cast<size_t>(width));
    std::vector<double> d_row(static_cast<size_t>(width));
    std::vector<int> v_row(static_cast<size_t>(width));
    std::vector<double> z_row(static_cast<size_t>(width) + 1);

#ifdef _OPENMP
#pragma omp for
#endif
    for (int y = 0; y < height; ++y) {
      const size_t row = static_cast<size_t>(y) * static_cast<size_t>(width);
      for (int x = 0; x < width; ++x) {
        f_row[static_cast<size_t>(x)] = (mask[row + static_cast<size_t>(x)] == 0U) ? 0.0 : kInf;
      }
      computeEDT1DNoAlloc(f_row, d_row, v_row, z_row);
      for (int x = 0; x < width; ++x) {
        tmp[row + static_cast<size_t>(x)] = d_row[static_cast<size_t>(x)];
      }
    }
  }

  dist_sq_out.assign(expected, kInf);

#ifdef _OPENMP
#pragma omp parallel
#endif
  {
    std::vector<double> f_col(static_cast<size_t>(height));
    std::vector<double> d_col(static_cast<size_t>(height));
    std::vector<int> v_col(static_cast<size_t>(height));
    std::vector<double> z_col(static_cast<size_t>(height) + 1);

#ifdef _OPENMP
#pragma omp for
#endif
    for (int x = 0; x < width; ++x) {
      for (int y = 0; y < height; ++y) {
        f_col[static_cast<size_t>(y)] =
          tmp[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)];
      }
      computeEDT1DNoAlloc(f_col, d_col, v_col, z_col);
      for (int y = 0; y < height; ++y) {
        dist_sq_out[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)] =
          d_col[static_cast<size_t>(y)];
      }
    }
  }
}

void ESDFUtils::computeEDT2D(int width,
  int height,
  const std::vector<uint8_t> & mask,
  std::vector<float> & dist_sq_out,
  EDTScratch & scratch)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("ESDFUtils::computeEDT2D: invalid width/height");
  }
  const size_t expected = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (mask.size() != expected) {
    throw std::invalid_argument("ESDFUtils::computeEDT2D: mask size mismatch");
  }

  const size_t max_dim = static_cast<size_t>(std::max(width, height));
  if (scratch.tmp.size() != expected) {
    scratch.tmp.resize(expected);
  }
  if (scratch.f.size() < max_dim) {
    scratch.f.resize(max_dim);
    scratch.d.resize(max_dim);
    scratch.v.resize(max_dim);
    scratch.z.resize(max_dim + 1);
  }
  if (dist_sq_out.size() != expected) {
    dist_sq_out.resize(expected);
  }

  float * f_ptr = scratch.f.data();
  float * d_ptr = scratch.d.data();
  int * v_ptr = scratch.v.data();
  float * z_ptr = scratch.z.data();
  const uint8_t * mask_ptr = mask.data();
  float * tmp_ptr = scratch.tmp.data();
  float * out_ptr = dist_sq_out.data();

  // Pass 1: 1D EDT along rows; write transposed into tmp (column-major for Pass 2 cache locality!)
  for (int y = 0; y < height; ++y) {
    const uint8_t * mrow = mask_ptr + static_cast<size_t>(y) * static_cast<size_t>(width);
    for (int x = 0; x < width; ++x) {
      f_ptr[x] = (mrow[x] == 0U) ? 0.0f : kInfF;
    }
    computeEDT1DFloat(f_ptr, width, d_ptr, v_ptr, z_ptr);
    for (int x = 0; x < width; ++x) {
      tmp_ptr[static_cast<size_t>(x) * static_cast<size_t>(height) + static_cast<size_t>(y)] = d_ptr[x];
    }
  }

  // Pass 2: 1D EDT along contiguous columns of transposed tmp
  for (int x = 0; x < width; ++x) {
    const float * col = tmp_ptr + static_cast<size_t>(x) * static_cast<size_t>(height);
    computeEDT1DFloat(col, height, d_ptr, v_ptr, z_ptr);
    for (int y = 0; y < height; ++y) {
      out_ptr[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)] = d_ptr[y];
    }
  }
}

}  // namespace rog_map
