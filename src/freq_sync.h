#pragma once
#include <cmath>
#include <complex>
#include <vector>

class FreqSync {
 public:
  using C = std::complex<double>;

  FreqSync(int nt, int frame, int skip = 0) : nt_(nt), frame_(frame), skip_(skip) {
    history_.assign(2 * (size_t)nt_, C(0, 0));
    products_.assign((size_t)nt_, C(0, 0));
    reset();
  }

  void reset() {
    for (auto& v : history_) v = C(0, 0);
    for (auto& v : products_) v = C(0, 0);
    write_pos_ = 0;
    product_pos_ = 0;
    n_ = 0;
    corr_sum_ = C(0, 0);
    corr_sum_skip_ = C(0, 0);
    energy_ = 0;
    candidate_ = Candidate();
    ignore_until_ = 0;
    eps_ = 0;
    locked_ = false;
    outliers_in_row_ = 0;
    preambles_ = 0;
    last_quality_ = 0;
    nco_phase_ = 0;
  }

  void feed(C x) {
    update_window_sums(x);
    if (n_ < 2 * (long long)nt_) return;  

    double quality = 0;
    if (energy_ / nt_ > MIN_POWER) quality = std::abs(corr_sum_) / energy_;

    look_for_preamble(quality);
  }

  C correct(C x) {
    C y = x * std::polar(1.0, -nco_phase_);
    nco_phase_ += 2.0 * M_PI * eps_;  
    if (nco_phase_ > M_PI) nco_phase_ -= 2.0 * M_PI;
    return y;
  }

  double eps() const { return eps_; }  
  bool locked() const { return locked_; }
  unsigned long long preambles() const { return preambles_; }
  double last_quality() const { return last_quality_; }

 private:
  static constexpr double QUALITY_THRESHOLD = 0.8;  
  static constexpr double MIN_POWER = 100.0;  
  static constexpr double SMOOTH = 0.05; 
  static constexpr double MAX_JUMP = 5e-4; 
  static constexpr int OUTLIERS_TO_RELOCK = 4;

  struct Candidate {
    bool exists = false;
    double quality = 0;
    C corr_sum = C(0, 0);  
    long long n = 0;     
  };


  void update_window_sums(C x) {
    size_t nt = (size_t)nt_;
    C x_nt_ago = history_[(write_pos_ + nt) % (2 * nt)];  // x[n - Nt]
    C product = x * std::conj(x_nt_ago);
    C product_nt_ago = products_[product_pos_];                     // p[n - Nt]
    C product_dropped = products_[(product_pos_ + skip_) % nt];     // p[n - (Nt - skip)]
    corr_sum_ += product - product_nt_ago;
    corr_sum_skip_ += product - product_dropped;
    products_[product_pos_] = product;
    product_pos_ = (product_pos_ + 1) % nt;
    energy_ += std::norm(x) - std::norm(x_nt_ago);
    if (energy_ < 0) energy_ = 0;
    history_[write_pos_] = x;
    write_pos_ = (write_pos_ + 1) % (2 * nt);
    n_++;
  }


  void look_for_preamble(double quality) {
    if (n_ >= ignore_until_ && quality > QUALITY_THRESHOLD) {
      if (!candidate_.exists || quality > candidate_.quality) {
        candidate_.exists = true;
        candidate_.quality = quality;
        candidate_.corr_sum = corr_sum_skip_;
        candidate_.n = n_;
      }
    }
    if (candidate_.exists && n_ - candidate_.n >= frame_ / 2) {
      update_eps(candidate_.corr_sum, candidate_.quality);
      ignore_until_ = candidate_.n + (frame_ * 3) / 4;
      candidate_ = Candidate();
    }
  }

  void update_eps(C corr_sum, double quality) {
    double eps_new = std::arg(corr_sum) / (2.0 * M_PI * nt_);
    last_quality_ = quality;

    if (!locked_ || outliers_in_row_ >= OUTLIERS_TO_RELOCK) {
      eps_ = eps_new;
      locked_ = true;
    } else if (std::fabs(eps_new - eps_) > MAX_JUMP) {
      outliers_in_row_++;
      return;
    } else {
      eps_ += SMOOTH * (eps_new - eps_);
    }
    outliers_in_row_ = 0;
    preambles_++;
  }

  int nt_, frame_, skip_;

  std::vector<C> history_; 
  std::vector<C> products_; 
  size_t write_pos_ = 0, product_pos_ = 0;
  long long n_ = 0; 
  C corr_sum_, corr_sum_skip_;
  double energy_ = 0;

  Candidate candidate_;
  long long ignore_until_ = 0;

  double eps_ = 0;
  bool locked_ = false;
  int outliers_in_row_ = 0;
  unsigned long long preambles_ = 0;
  double last_quality_ = 0;
  double nco_phase_ = 0;  
};
