// ImGui-интерфейс: график сигнала, полярный график, водопад, отладка, логи, управление.
// Отдельный исполняемый файл gui, main.cpp не меняется: подключаем его как есть, его main переименован.
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION
#endif
#include <GLFW/glfw3.h>
#include <SoapySDR/Logger.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdarg>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "imgui.h"
#include "implot.h"

#define main cli_main
#include "main8.cpp"
#undef main

// ImGui-интерфейс (./gui): график сигнала, полярный график, водопад, отладка, логи, управление.
// Потоки: UI (run_gui) | SDR (SdrWorker) | DSP (Dsp) | асинхронный iio_info (IioScan).
// Консольные rx/tx из main.cpp не затронуты: SdrWorker повторяет run(), но в потоке и с параметрами на лету.

// Логгер (потокобезопасный) и живые параметры (UI пишет, потоки читают)

struct LogLine {
  int level;  // 0 - info, 1 - warning, 2 - error
  std::string text;
};

class Logger {
 public:
  static Logger& get() {
    static Logger l;
    return l;
  }
  void add(int level, const std::string& s) {
    {
      std::lock_guard<std::mutex> lk(m_);
      lines_.push_back({level, s});
      if (lines_.size() > 4000) lines_.erase(lines_.begin(), lines_.begin() + 1000);
    }
    std::fputs((s + "\n").c_str(), stdout);
  }
  __attribute__((format(printf, 3, 4))) void addf(int level, const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    add(level, buf);
  }
  template <class F>
  void with_lines(F&& f) {
    std::lock_guard<std::mutex> lk(m_);
    f(lines_);
  }
  void clear() {
    std::lock_guard<std::mutex> lk(m_);
    lines_.clear();
  }

 private:
  std::mutex m_;
  std::deque<LogLine> lines_;
};

#define LOGI(...) Logger::get().addf(0, __VA_ARGS__)
#define LOGW(...) Logger::get().addf(1, __VA_ARGS__)
#define LOGE(...) Logger::get().addf(2, __VA_ARGS__)

// Живые параметры. Поток UI меняет, SDR-поток и DSP-поток читают.
struct Params {
  std::atomic<double> rx_gain{RX_GAIN};      // дБ, у Pluto 0..73
  std::atomic<double> tx_gain{TX_GAIN};      // дБ, мощность TX: -89..0
  std::atomic<int> tx_amp{TX_AMPLITUDE};     // цифровая амплитуда символа, максимум 2047
  std::atomic<int> mod{(int)MODULATION};     // 0 - BPSK, 1 - QPSK
  std::atomic<bool> tx_enabled{true};  // передавать или только принимать
  std::atomic<bool> save_files{false}; // писать rxdata.pcm / txdata.pcm

  // частотная синхронизация по преамбуле (коррекция сдвига несущих плат)
  std::atomic<bool> fsync_enabled{true};

  // символьная синхронизация (глава 6)
  std::atomic<bool> sync_enabled{true};
  static constexpr double BLOOP0 = 0.05, ZETA0 = 3.0, GD0 = 1.0;  // значения по умолчанию (как в script.py)
  std::atomic<double> bloop{BLOOP0};
  std::atomic<double> zeta{ZETA0};
  std::atomic<double> gd{GD0};
};

// DSP-поток. SDR-поток кладет сюда сырые буферы (push), UI забирает готовые данные (snapshot).
// Здесь: пик/сдвиг частоты, согласованный фильтр (SPS отсчетов), символьная синхронизация
// (интерполятор -> детектор Гарднера -> ПИ-фильтр -> контроллер, портировано из script.py, гл. 6),
// строки водопада (FFT).


template <class T>
struct Ring {
  std::vector<T> buf;
  size_t head = 0, count = 0;
  void init(size_t cap) {
    buf.assign(cap, T());
    head = 0;
    count = 0;
  }
  void clear() {
    head = 0;
    count = 0;
  }
  void push(T v) {
    buf[head] = v;
    head = (head + 1) % buf.size();
    if (count < buf.size()) count++;
  }
  void copy_last(size_t n, std::vector<T>& out) const {
    n = std::min(n, count);
    out.resize(n);
    size_t start = (head + buf.size() - n) % buf.size();
    for (size_t i = 0; i < n; i++) out[i] = buf[(start + i) % buf.size()];
  }
};

struct RawBuf {
  std::vector<int16_t> data;  // I,Q,I,Q...
  long long time_ns = 0;
};

// Символьная синхронизация по главе 6 SDR4Engineers (код 6.2 - 6.5)
class Gardner {
 public:
  using C = std::complex<double>;

  void set_gains(double bloop, double zeta, double gd) {
    double theta = bloop / (SPS * (zeta + 0.25 / zeta));
    double delta = 1 + 2 * zeta * theta + theta * theta;
    pg_ = -4 * zeta * theta / (delta * gd * SPS);
    ig_ = -4 * theta * theta / (delta * gd * SPS);
  }
  void reset_state() {
    for (auto& s : st_) s = 0;
    for (auto& t : ted_) t = 0;
    for (auto& h : hist_) h = false;
    trigger_ = false;
    mu_ = 0;
    counter_ = 0;
    lf_state_ = 0;
    lf_prev_ = 0;
    n_ = 0;
  }
  double mu() const { return mu_; }

  // emit(symbol, tau): tau - положение символа в отсчетах (mu=0 соответствует отсчету n-2)
  template <class F>
  void step(C x, F&& emit) {
    const double a = 0.5;
    C y[4] = {x, st_[0], st_[1], st_[2]};
    C r0 = y[2];
    C r1 = -a * y[0] + (1 + a) * y[1] - (1 - a) * y[2] - a * y[3];
    C r2 = a * y[0] - a * y[1] - a * y[2] + a * y[3];
    C out = r0 + r1 * mu_ + r2 * (mu_ * mu_);
    st_[2] = st_[1];
    st_[1] = st_[0];
    st_[0] = x;
    const double mu_used = mu_;

    if (trigger_) emit(out, (double)n_ - 2.0 + mu_used);

    bool any = false;
    int ntrig = trigger_ ? 1 : 0;
    for (int i = 1; i < SPS; i++) {
      any = any || hist_[i];
      ntrig += hist_[i] ? 1 : 0;
    }
    double e = 0.0;
    if (trigger_ && !any) {
      C mid = (ted_[SPS / 2 - SPS % 2] + ted_[SPS / 2]) * 0.5;
      e = mid.real() * (ted_[0].real() - out.real()) + mid.imag() * (ted_[0].imag() - out.imag());
    }
    if (ntrig == 1) {
      for (int i = 0; i < SPS - 1; i++) ted_[i] = ted_[i + 1];
      ted_[SPS - 1] = out;
    } else if (ntrig > 1) {
      for (int i = 0; i < SPS - 2; i++) ted_[i] = ted_[i + 2];
      ted_[SPS - 2] = 0;
      ted_[SPS - 1] = out;
    }

    // ПИ-фильтр петли (6.4)
    double loop_out = lf_prev_ + lf_state_;
    double g = e * pg_ + loop_out;
    lf_state_ = loop_out;
    lf_prev_ = e * ig_;

    // контроллер интерполяции (6.5)
    double d = g + 1.0 / SPS;
    d = std::min(std::max(d, 0.5 / SPS), 2.0 / SPS);  // защита от ухода петли
    for (int i = 0; i < SPS - 1; i++) hist_[i] = hist_[i + 1];
    hist_[SPS - 1] = trigger_;
    trigger_ = counter_ < d;
    if (trigger_) mu_ = counter_ / d;
    counter_ -= d;
    counter_ -= std::floor(counter_);
    n_++;
  }

 private:
  C st_[3];
  C ted_[SPS];
  bool hist_[SPS] = {};
  bool trigger_ = false;
  double mu_ = 0, counter_ = 0, lf_state_ = 0, lf_prev_ = 0, pg_ = 0, ig_ = 0;
  long long n_ = 0;
};

struct DspStats {
  double buffers = 0;
  double dropped = 0;
  int peak_buf = 0;      // пик последнего буфера
  int peak_period = 0;   // пик за последний период печати (как в консоли)
  double f_khz = 0;      // сдвиг частоты между платами
  double sync_pos = 0;   // положение отсчета внутри символа
  double sync_step = 0;  // отсчетов на символ (в среднем)
  double rms = 0;        // RMS после согласованного фильтра, до нормировки
  double eps_khz = 0;    // сдвиг частоты по преамбуле (eps * fs), кГц
  double fs_metric = 0;  // нормированный максимум корреляции преамбулы (1 - идеально)
  double fs_frames = 0;  // сколько преамбул принято
  bool fs_locked = false;
  bool noise = true;
};

class Dsp {
 public:
  static constexpr int FFT_N = 256;
  static constexpr int WF_ROWS = 160;
  static constexpr int WF_DECIM = 12;  // строка водопада раз в 12 буферов (~23 мс)

  struct Snapshot {
    std::vector<float> ti, tq;  // сырые отсчеты
    std::vector<float> fi, fq;  // после согласованного фильтра, нормированные
    std::vector<float> si, sq;  // символы после синхронизации
    std::vector<float> tau;     // положение отсчета внутри символа
    std::vector<float> wf;      // WF_ROWS x FFT_N, dBFS, строка 0 - самая новая
    int wf_rows = WF_ROWS, wf_cols = FFT_N;
    DspStats st;
  };

  Dsp() {
    t_i_.init(32768);
    t_q_.init(32768);
    f_i_.init(8192);
    f_q_.init(8192);
    s_i_.init(4096);
    s_q_.init(4096);
    tau_.init(1000);
    wf_.assign((size_t)WF_ROWS * FFT_N, -200.0f);
    for (int i = 0; i < FFT_N; i++) win_[i] = 0.5f - 0.5f * std::cos(2.0f * (float)M_PI * i / (FFT_N - 1));
    for (int i = 0; i < FFT_N; i++) wsum_ += win_[i];
  }
  ~Dsp() {
    run_ = false;
    cv_.notify_all();
    if (th_.joinable()) th_.join();
  }

  void start() {  // поток DSP нужен только в режиме gui, поэтому запускаем явно
    if (!th_.joinable()) th_ = std::thread(&Dsp::loop, this);
  }
  void set_params(Params* p) { params_ = p; }
  void reset() { reset_req_ = true; }  // выполнится в DSP-потоке

  // вызывается из SDR-потока: быстро кладем буфер в очередь
  void push(const int16_t* iq, size_t n_complex, long long time_ns) {
    RawBuf b;
    b.data.assign(iq, iq + 2 * n_complex);
    b.time_ns = time_ns;
    {
      std::lock_guard<std::mutex> lk(qm_);
      if (q_.size() >= 64) {
        q_.pop_front();
        dropped_++;
      }
      q_.push_back(std::move(b));
    }
    cv_.notify_one();
  }

  // вызывается из UI-потока
  void snapshot(Snapshot& o, size_t time_n, size_t filt_n, size_t sym_n) {
    std::lock_guard<std::mutex> lk(om_);
    t_i_.copy_last(time_n, o.ti);
    t_q_.copy_last(time_n, o.tq);
    f_i_.copy_last(filt_n, o.fi);
    f_q_.copy_last(filt_n, o.fq);
    s_i_.copy_last(sym_n, o.si);
    s_q_.copy_last(sym_n, o.sq);
    tau_.copy_last(1000, o.tau);
    o.wf.resize((size_t)WF_ROWS * FFT_N);
    for (int r = 0; r < WF_ROWS; r++) {
      int src = ((int)wf_head_ - 1 - r + 2 * WF_ROWS) % WF_ROWS;
      std::copy(wf_.begin() + (size_t)src * FFT_N, wf_.begin() + (size_t)(src + 1) * FFT_N,
                o.wf.begin() + (size_t)r * FFT_N);
    }
    o.st = stats_;
    o.st.dropped = (double)dropped_.load();
  }

 private:
  using C = std::complex<double>;

  void do_reset() {
    {
      std::lock_guard<std::mutex> lk(om_);
      t_i_.clear();
      t_q_.clear();
      f_i_.clear();
      f_q_.clear();
      s_i_.clear();
      s_q_.clear();
      tau_.clear();
      std::fill(wf_.begin(), wf_.end(), -200.0f);
      wf_head_ = 0;
      stats_ = DspStats();
    }
    {
      std::lock_guard<std::mutex> lk(qm_);
      q_.clear();
    }
    dropped_ = 0;
    gard_.reset_state();
    fs_.reset();
    for (auto& v : mf_buf_) v = 0;
    mf_pos_ = 0;
    mf_sum_ = 0;
    pw_ = -1;
    buf_count_ = 0;
    last_time_ns_ = 0;
    rot_ = 0;
    peak_period_ = 0;
    last_tau_ = -1;
    step_avg_ = 0;
  }

  void loop() {
    do_reset();
    while (run_) {
      if (reset_req_.exchange(false)) do_reset();
      RawBuf b;
      {
        std::unique_lock<std::mutex> lk(qm_);
        cv_.wait_for(lk, std::chrono::milliseconds(100), [&] { return !q_.empty() || !run_; });
        if (q_.empty()) continue;
        b = std::move(q_.front());
        q_.pop_front();
      }
      process(b);
    }
  }

  void fft(std::complex<float>* a) {
    const int N = FFT_N;
    for (int i = 1, j = 0; i < N; i++) {
      int bit = N >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) std::swap(a[i], a[j]);
    }
    for (int len = 2; len <= N; len <<= 1) {
      float ang = -2.0f * (float)M_PI / len;
      std::complex<float> wl(std::cos(ang), std::sin(ang));
      for (int i = 0; i < N; i += len) {
        std::complex<float> w(1, 0);
        for (int j = 0; j < len / 2; j++) {
          std::complex<float> u = a[i + j], v = a[i + j + len / 2] * w;
          a[i + j] = u + v;
          a[i + j + len / 2] = u - v;
          w *= wl;
        }
      }
    }
  }

  void process(const RawBuf& b) {
    Params& P = *params_;
    const size_t n = b.data.size() / 2;
    if (n == 0) return;
    buf_count_++;

    const double bl = P.bloop, ze = P.zeta, gd = P.gd;
    if (bl != c_bloop_ || ze != c_zeta_ || gd != c_gd_) {
      gard_.set_gains(bl, ze, gd);
      c_bloop_ = bl;
      c_zeta_ = ze;
      c_gd_ = gd;
    }

    // пик и оценка сдвига частоты (как в консольной версии)
    int peak = 0;
    for (size_t i = 0; i < 2 * n; i++) peak = std::max(peak, std::abs((int)b.data[i]));
    peak_period_ = std::max(peak_period_, peak);
    for (size_t i = 1; i < n; i++) {
      C cur(b.data[2 * i], b.data[2 * i + 1]);
      C prev(b.data[2 * (i - 1)], b.data[2 * (i - 1) + 1]);
      rot_ += cur * std::conj(prev);
    }

    // проход 0: частотная синхронизация. Оценка eps идет по сырым отсчетам (преамбула),
    // коррекция exp(-i*2*pi*eps*n) применяется, если включена галочка.
    const bool fsync_on = P.fsync_enabled;
    xc_.resize(n);
    for (size_t k = 0; k < n; k++) {
      C x(b.data[2 * k], b.data[2 * k + 1]);
      fs_.feed(x);
      xc_[k] = fsync_on ? fs_.correct(x) : x;
    }

    // проход 1: согласованный фильтр (скользящее среднее по SPS отсчетам)
    yr_.resize(n);
    yi_.resize(n);
    double pow_sum = 0;
    for (size_t k = 0; k < n; k++) {
      C x = xc_[k];
      mf_sum_ += x - mf_buf_[mf_pos_];
      mf_buf_[mf_pos_] = x;
      mf_pos_ = (mf_pos_ + 1) % SPS;
      C y = mf_sum_ / (double)SPS;
      yr_[k] = y.real();
      yi_[k] = y.imag();
      pow_sum += std::norm(y);
    }
    if (pw_ < 0) pw_ = pow_sum / n + 1e-6;

    // проход 2: нормировка (медленная АРУ) и символьная синхронизация
    sym_tmp_.clear();
    const double alpha = 2e-5;
    const bool sync_on = P.sync_enabled;
    fi_tmp_.resize(n);
    fq_tmp_.resize(n);
    for (size_t k = 0; k < n; k++) {
      pw_ += alpha * ((yr_[k] * yr_[k] + yi_[k] * yi_[k]) - pw_);
      double sc = 1.0 / std::sqrt(pw_ + 1e-9);
      C yn(yr_[k] * sc, yi_[k] * sc);
      fi_tmp_[k] = (float)yn.real();
      fq_tmp_[k] = (float)yn.imag();
      if (sync_on) {
        gard_.step(yn, [&](C s, double tau) {
          sym_tmp_.push_back({(float)s.real(), (float)s.imag(), (float)std::fmod(tau, (double)SPS)});
          if (last_tau_ >= 0) step_avg_ += 0.01 * ((tau - last_tau_) - step_avg_);
          last_tau_ = tau;
        });
      }
    }

    // строка водопада
    bool new_row = (buf_count_ % WF_DECIM) == 0 && n >= (size_t)FFT_N;
    if (new_row) {
      std::vector<float> row(FFT_N, 0.0f);
      int segs = (int)(n / FFT_N);
      std::complex<float> a[FFT_N];
      for (int s = 0; s < segs; s++) {
        for (int i = 0; i < FFT_N; i++) {
          size_t idx = (size_t)s * FFT_N + i;
          a[i] = std::complex<float>(b.data[2 * idx], b.data[2 * idx + 1]) * (win_[i] / 2048.0f);
        }
        fft(a);
        for (int i = 0; i < FFT_N; i++) row[i] += std::norm(a[i]) / (wsum_ * wsum_);
      }
      for (int i = 0; i < FFT_N; i++) row[i] = 10.0f * std::log10(row[i] / segs + 1e-12f);
      wf_row_.assign(FFT_N, 0.0f);
      for (int i = 0; i < FFT_N; i++) wf_row_[i] = row[(i + FFT_N / 2) % FFT_N];  // fftshift
    }

    // печать в лог раз в PRINT_EVERY буферов (формат как в консольной версии)
    bool print = (buf_count_ % PRINT_EVERY) == 1;
    double f_khz = 0;
    if (print) {
      f_khz = std::arg(rot_) * SAMPLE_RATE / (2.0 * M_PI) / 1e3;
      long long diff = (last_time_ns_ == 0) ? 0 : (b.time_ns - last_time_ns_);
      LOGI("Buffer: %.0f - TimeDiff: %lld | прием: пик %4d из 2047, сдвиг частоты ~%+.2f кГц%s",
           (double)buf_count_, diff, peak_period_, f_khz,
           peak_period_ < NOISE_PEAK ? "  - только шум, другая плата не передает?" : "");
    }

    // публикация для UI
    {
      std::lock_guard<std::mutex> lk(om_);
      for (size_t k = 0; k < n; k++) {
        t_i_.push((float)xc_[k].real());  // сигнал после частотной коррекции (без нее - сырой)
        t_q_.push((float)xc_[k].imag());
        f_i_.push(fi_tmp_[k]);
        f_q_.push(fq_tmp_[k]);
      }
      for (auto& s : sym_tmp_) {
        s_i_.push(s[0]);
        s_q_.push(s[1]);
        tau_.push(s[2]);
      }
      if (new_row) {
        std::copy(wf_row_.begin(), wf_row_.end(), wf_.begin() + (size_t)wf_head_ * FFT_N);
        wf_head_ = (wf_head_ + 1) % WF_ROWS;
      }
      stats_.buffers = (double)buf_count_;
      stats_.peak_buf = peak;
      if (print) {
        stats_.peak_period = peak_period_;
        stats_.f_khz = f_khz;
        stats_.noise = peak_period_ < NOISE_PEAK;
      }
      stats_.rms = std::sqrt(pw_);
      stats_.eps_khz = fs_.eps() * SAMPLE_RATE / 1e3;
      stats_.fs_metric = fs_.last_quality();
      stats_.fs_frames = (double)fs_.preambles();
      stats_.fs_locked = fs_.locked();
      stats_.sync_step = step_avg_;
      if (!sym_tmp_.empty()) stats_.sync_pos = sym_tmp_.back()[2];
    }
    if (print) {
      peak_period_ = 0;
      rot_ = 0;
    }
    last_time_ns_ = b.time_ns;
  }

  Params* params_ = nullptr;
  std::thread th_;
  std::atomic<bool> run_{true};
  std::atomic<bool> reset_req_{false};

  // очередь SDR -> DSP
  std::mutex qm_;
  std::condition_variable cv_;
  std::deque<RawBuf> q_;
  std::atomic<unsigned long long> dropped_{0};

  // данные для UI (под om_)
  std::mutex om_;
  Ring<float> t_i_, t_q_, f_i_, f_q_, s_i_, s_q_, tau_;
  std::vector<float> wf_;
  size_t wf_head_ = 0;
  DspStats stats_;

  // состояние только DSP-потока
  Gardner gard_;
  FreqSync fs_{PREAMBLE_NT, FRAME_SAMPLES};
  std::vector<C> xc_;  // отсчеты буфера после частотной коррекции
  double c_bloop_ = -1, c_zeta_ = -1, c_gd_ = -1;
  C mf_buf_[SPS];
  int mf_pos_ = 0;
  C mf_sum_ = 0;
  double pw_ = -1;
  unsigned long long buf_count_ = 0;
  long long last_time_ns_ = 0;
  C rot_ = 0;
  int peak_period_ = 0;
  double last_tau_ = -1, step_avg_ = 0;
  float win_[FFT_N];
  float wsum_ = 0;
  std::vector<double> yr_, yi_;
  std::vector<float> fi_tmp_, fq_tmp_, wf_row_;
  std::vector<std::array<float, 3>> sym_tmp_;
};

// SDR-поток: то же, что run(), но в отдельном потоке и с параметрами на лету. Все вызовы SoapySDR
// делаются только из этого потока. UI только ставит флаги/параметры, поэтому окно не зависает
// ни на открытии устройства, ни на остановке.



class SdrWorker {
 public:
  enum State { Idle = 0, Starting, Running, Stopping };
  struct Config {
    std::string uri = "usb:0.1.5";
    bool is_tx = true;  // режим как в ./main tx / ./main rx
    double freq1 = ::freq1;
    double freq2 = ::freq2;
  };

  ~SdrWorker() {
    request_stop();
    join_blocking();
  }

  State state() const { return (State)state_.load(); }
  unsigned long long tx_failed() const { return tx_failed_; }
  unsigned long long tx_sent() const { return tx_sent_; }
  unsigned long long read_errors() const { return read_errors_; }
  unsigned mtu() const { return mtu_; }

  bool start(const Config& c, Params* p, Dsp* d) {
    if (state_ != Idle) return false;
    join();
    cfg_ = c;
    params_ = p;
    dsp_ = d;
    stop_ = false;
    tx_failed_ = tx_sent_ = read_errors_ = 0;
    mtu_ = 0;
    state_ = Starting;
    th_ = std::thread(&SdrWorker::run, this);
    return true;
  }

  void request_stop() {
    stop_ = true;
    int e = Running;
    if (!state_.compare_exchange_strong(e, Stopping)) {
      e = Starting;
      state_.compare_exchange_strong(e, Stopping);
    }
  }

  // вызывать из UI, когда state() == Idle: поток уже закончил, join мгновенный
  void join() {
    if (state_ == Idle && th_.joinable()) th_.join();
  }
  void join_blocking() {
    if (th_.joinable()) th_.join();
  }

 private:
  void run() {
    Params& P = *params_;
    SoapySDRDevice* sdr = make_device(cfg_.uri.c_str());
    if (sdr == NULL) {
      LOGE("SoapySDRDevice_make fail: %s", SoapySDRDevice_lastError());
      state_ = Idle;
      return;
    }

    double rx_freq = cfg_.freq1, tx_freq = cfg_.freq2;
    const char* mode = "rx";
    const char* filename = "rxdata.pcm";
    if (cfg_.is_tx) {
      rx_freq = cfg_.freq2;
      tx_freq = cfg_.freq1;
      mode = "tx";
      filename = "txdata.pcm";
    }
    LOGI("Режим: %s, устройство: %s", mode, cfg_.uri.c_str());
    LOGI("TX %.0f МГц, RX %.0f МГц, %s, %d отсчетов на символ", tx_freq / 1e6, rx_freq / 1e6,
         P.mod == 1 ? "QPSK" : "BPSK", SPS);

    SoapySDRDevice_setSampleRate(sdr, SOAPY_SDR_RX, 0, SAMPLE_RATE);
    SoapySDRDevice_setSampleRate(sdr, SOAPY_SDR_TX, 0, SAMPLE_RATE);
    SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_RX, 0, rx_freq, NULL);
    SoapySDRDevice_setFrequency(sdr, SOAPY_SDR_TX, 0, tx_freq, NULL);

    size_t channels[] = {0};
    double cur_rx = P.rx_gain, cur_tx = P.tx_gain;
    SoapySDRDevice_setGain(sdr, SOAPY_SDR_RX, channels[0], cur_rx);
    SoapySDRDevice_setGain(sdr, SOAPY_SDR_TX, channels[0], cur_tx);

    SoapySDRStream* rxStream = SoapySDRDevice_setupStream(sdr, SOAPY_SDR_RX, SOAPY_SDR_CS16, channels, 1, NULL);
    SoapySDRStream* txStream = SoapySDRDevice_setupStream(sdr, SOAPY_SDR_TX, SOAPY_SDR_CS16, channels, 1, NULL);
    if (rxStream == NULL || txStream == NULL) {
      LOGE("setupStream fail: %s", SoapySDRDevice_lastError());
      if (rxStream) SoapySDRDevice_closeStream(sdr, rxStream);
      if (txStream) SoapySDRDevice_closeStream(sdr, txStream);
      SoapySDRDevice_unmake(sdr);
      state_ = Idle;
      return;
    }
    SoapySDRDevice_activateStream(sdr, rxStream, 0, 0, 0);
    SoapySDRDevice_activateStream(sdr, txStream, 0, 0, 0);

    size_t rx_mtu = SoapySDRDevice_getStreamMTU(sdr, rxStream);
    size_t tx_mtu = SoapySDRDevice_getStreamMTU(sdr, txStream);
    mtu_ = (unsigned)rx_mtu;
    LOGI("MTU - TX: %zu, RX: %zu", tx_mtu, rx_mtu);
    std::vector<int16_t> rx_buffer(2 * rx_mtu), tx_buff(2 * tx_mtu);

    int cur_amp = P.tx_amp, cur_mod = P.mod;
    auto build_tx = [&] {
      tx_build_buffer(tx_buff.data(), tx_mtu, cur_mod == 1 ? TX_QPSK : TX_BPSK);
      if (cur_amp != TX_AMPLITUDE) {  // tx_build_buffer строит с TX_AMPLITUDE, амплитуду на лету меняем масштабом
        int amp = std::min(std::max(cur_amp, 1), 2047);
        for (size_t i = 2 * TX_HEADER_SAMPLES; i < 2 * tx_mtu; i++)
          tx_buff[i] = (int16_t)((int32_t)tx_buff[i] * amp / TX_AMPLITUDE);
      }
      for (size_t i = 0; i < 2; i++) {  // флаги заголовка, время пишется в цикле
        tx_buff[0 + i] = (int16_t)0xffff;
        tx_buff[10 + i] = (int16_t)0xffff;
      }
    };
    build_tx();

    const long timeoutUs = 400000;
    long long last_time = 0;
    FILE* file = nullptr;
    void* rx_buffs[] = {rx_buffer.data()};

    // выбрасываем мусор из RX перед стартом
    for (size_t n = 0; n < 128 && !stop_;) {
      int flags;
      long long timeNs;
      int sr = SoapySDRDevice_readStream(sdr, rxStream, rx_buffs, rx_mtu, &flags, &timeNs, timeoutUs);
      if (sr < 0) continue;
      n++;
    }

    int expected = Starting;
    state_.compare_exchange_strong(expected, Running);
    LOGI("Start...");

    auto last_gain_apply = std::chrono::steady_clock::now();
    double rx_pending = cur_rx, tx_pending = cur_tx;  // значения с ползунков, ждущие успокоения
    auto rx_pending_since = last_gain_apply, tx_pending_since = last_gain_apply;
    int consecutive_err = 0;

    while (!stop_) {
      int flags;
      long long timeNs = last_time;
      int sr = SoapySDRDevice_readStream(sdr, rxStream, rx_buffs, rx_mtu, &flags, &timeNs, timeoutUs);
      if (sr < 0) {
        read_errors_++;
        if (++consecutive_err >= 50) {
          LOGE("readStream: 50 ошибок подряд (%d), останавливаемся. Устройство отключено?", sr);
          break;
        }
        continue;
      }
      consecutive_err = 0;

      dsp_->push(rx_buffer.data(), (size_t)sr, timeNs);

      if (P.save_files) {
        if (!file) {
          file = fopen(filename, "wb");
          LOGI("Запись принятого в %s", filename);
        }
        if (file) fwrite(rx_buffer.data(), 2 * sizeof(int16_t), sr, file);
      } else if (file) {
        fclose(file);
        file = nullptr;
        LOGI("Запись в файл остановлена");
      }

      last_time = timeNs;

      // живые параметры (не чаще раза в 100 мс, чтобы не мешать таймингу TX)
      auto now = std::chrono::steady_clock::now();
      if (now - last_gain_apply > std::chrono::milliseconds(100)) {
        last_gain_apply = now;
        // Усиление применяем только когда ползунок "успокоился" (300 мс без изменений):
        // setGain - синхронный запрос к AD9361 по USB, он блокирует этот же поток, который
        // читает RX и шлёт TX с меткой на 4 мс вперёд. При перетаскивании ползунка такие
        // вызовы шли подряд, метки времени уезжали в прошлое и TX переставал уходить.
        bool gain_changed = false;
        double g = P.rx_gain;
        if (g != rx_pending) { rx_pending = g; rx_pending_since = now; }
        if (rx_pending != cur_rx && now - rx_pending_since > std::chrono::milliseconds(300)) {
          if (SoapySDRDevice_setGain(sdr, SOAPY_SDR_RX, channels[0], rx_pending) != 0)
            LOGW("setGain rx fail: %s", SoapySDRDevice_lastError());
          else
            LOGI("RX gain = %.1f дБ", rx_pending);
          cur_rx = rx_pending;
          gain_changed = true;
        }
        g = P.tx_gain;
        if (g != tx_pending) { tx_pending = g; tx_pending_since = now; }
        if (tx_pending != cur_tx && now - tx_pending_since > std::chrono::milliseconds(300)) {
          if (SoapySDRDevice_setGain(sdr, SOAPY_SDR_TX, channels[0], tx_pending) != 0)
            LOGW("setGain tx fail: %s", SoapySDRDevice_lastError());
          else
            LOGI("TX мощность = %.1f дБ", tx_pending);
          cur_tx = tx_pending;
          gain_changed = true;
        }
        if (gain_changed) {  // после блокирующего setGain в RX накопились старые буферы: перечитываем, чтобы метки времени снова были свежими
          for (int n = 0; n < 8 && !stop_;) {
            int fl;
            long long tns = last_time;
            int r = SoapySDRDevice_readStream(sdr, rxStream, rx_buffs, rx_mtu, &fl, &tns, timeoutUs);
            if (r < 0) continue;
            last_time = tns;
            n++;
          }
        }
        int a = P.tx_amp, m = P.mod;
        if (a != cur_amp || m != cur_mod) {
          cur_amp = a;
          cur_mod = m;
          build_tx();
          LOGI("TX: %s, амплитуда %d", m == 1 ? "QPSK" : "BPSK", a);
        }
      }

      if (!P.tx_enabled) continue;

      long long tx_time = last_time + (4 * 1000 * 1000);  // на 4 [мс] в будущее
      for (size_t i = 0; i < 8; i++) {
        uint8_t b = (tx_time >> (i * 8)) & 0xff;
        tx_buff[2 + i] = (int16_t)(b << 4);
      }
      void* tx_buffs[] = {tx_buff.data()};
      flags = SOAPY_SDR_HAS_TIME;
      int st = SoapySDRDevice_writeStream(sdr, txStream, (const void* const*)tx_buffs, tx_mtu, &flags, tx_time, timeoutUs);
      if ((size_t)st != tx_mtu) {
        tx_failed_++;
        if (tx_failed_ <= 20 || tx_failed_ % 500 == 0) LOGW("TX Failed: %i (всего %llu)", st, (unsigned long long)tx_failed_);
      } else {
        tx_sent_++;
      }
    }

    LOGI("Остановка...");
    if (file) fclose(file);
    SoapySDRDevice_deactivateStream(sdr, rxStream, 0, 0);
    SoapySDRDevice_deactivateStream(sdr, txStream, 0, 0);
    SoapySDRDevice_closeStream(sdr, rxStream);
    SoapySDRDevice_closeStream(sdr, txStream);
    SoapySDRDevice_unmake(sdr);
    LOGI("Остановлено");
    state_ = Idle;
  }

  Config cfg_;
  Params* params_ = nullptr;
  Dsp* dsp_ = nullptr;
  std::thread th_;
  std::atomic<int> state_{Idle};
  std::atomic<bool> stop_{false};
  std::atomic<unsigned long long> tx_failed_{0}, tx_sent_{0}, read_errors_{0};
  std::atomic<unsigned> mtu_{0};
};

// Асинхронный запуск "iio_info -s" (чтобы окно не зависало) + разбор [usb:..]/[ip:..]

class IioScan {
 public:
  ~IioScan() {
    if (th_.joinable()) th_.join();
  }
  bool busy() const { return busy_; }
  int version() const { return version_; }

  void refresh(const std::string& tool_path) {
    if (busy_.exchange(true)) return;
    if (th_.joinable()) th_.join();
    th_ = std::thread([this, tool_path] {
      std::string out;
      FILE* p = popen((tool_path + " -s 2>&1").c_str(), "r");
      if (p) {
        char buf[512];
        while (std::fgets(buf, sizeof(buf), p)) out += buf;
        pclose(p);
      } else {
        out = "popen failed\n";
      }
      std::vector<std::string> uris;
      for (const char* tag : {"[usb:", "[ip:"}) {
        size_t pos = 0;
        while ((pos = out.find(tag, pos)) != std::string::npos) {
          size_t end = out.find(']', pos);
          if (end == std::string::npos) break;
          uris.push_back(out.substr(pos + 1, end - pos - 1));
          pos = end;
        }
      }
      {
        std::lock_guard<std::mutex> lk(m_);
        output_ = out.empty() ? "(пустой вывод)\n" : out;
        uris_ = uris;
      }
      version_++;
      busy_ = false;
    });
  }

  std::string output() {
    std::lock_guard<std::mutex> lk(m_);
    return output_;
  }
  std::vector<std::string> uris() {
    std::lock_guard<std::mutex> lk(m_);
    return uris_;
  }

 private:
  std::mutex m_;
  std::string output_ = "(еще не сканировали)";
  std::vector<std::string> uris_;
  std::atomic<bool> busy_{false};
  std::atomic<int> version_{0};
  std::thread th_;
};

static Params g_params;
static Dsp g_dsp;
static SdrWorker g_worker;
static IioScan g_iio;

static void soapy_log(const SoapySDRLogLevel lvl, const char* msg) {
  int l = (int)lvl;
  int level = l <= 3 ? 2 : (l == 4 ? 1 : 0);
  const char* tag = l <= 3 ? "ERROR" : (l == 4 ? "WARNING" : "INFO");
  Logger::get().addf(level, "[%s] %s", tag, msg);
}

struct Ui {
  // управление
  int mode = 0;  // 0 - TX, 1 - RX (как ./main tx / rx)
  char uri[64] = "usb:0.1.5";
  char iio_path[256] = "/Library/Frameworks/iio.framework/Tools/iio_info";
  float freq1_mhz = 821.0f, freq2_mhz = 766.0f;
  int uri_sel = -1;
  int iio_ver_seen = 0;
  // графики
  int time_n = 3840;
  bool autofit = true, show_i = true, show_q = true, show_mag = false;
  int polar_view = 2;  // 0 - после MF, 1 - символы, 2 - оба
  int cmap = ImPlotColormap_Viridis;  // палитра водопада по умолчанию
  float gamma = 1.0f, db_min = -100.0f, db_max = -10.0f;
  bool autoscroll = true;
};

static std::vector<float> g_xs;

static const ImVec4 COL_I(0.30f, 0.55f, 1.00f, 1.0f);
static const ImVec4 COL_Q(1.00f, 0.35f, 0.35f, 1.0f);

static void draw_time(Ui& ui, const Dsp::Snapshot& s) {
  ImGui::SliderInt("окно, отсчетов", &ui.time_n, 480, 32768, "%d", ImGuiSliderFlags_Logarithmic);
  ImGui::SameLine();
  ImGui::Checkbox("автомасштаб Y", &ui.autofit);
  ImGui::SameLine();
  ImGui::Checkbox("I", &ui.show_i);
  ImGui::SameLine();
  ImGui::Checkbox("Q", &ui.show_q);
  ImGui::SameLine();
  ImGui::Checkbox("|z|", &ui.show_mag);

  const int n = (int)s.ti.size();
  if ((int)g_xs.size() < n) {
    g_xs.resize(n);
    for (int i = 0; i < n; i++) g_xs[i] = (float)i;
  }
  if (ImPlot::BeginPlot("##time", ImVec2(-1, -1))) {
    ImPlot::SetupAxes("отсчет", "амплитуда", 0, ui.autofit ? ImPlotAxisFlags_AutoFit : 0);
    ImPlot::SetupAxisLimits(ImAxis_X1, 0, std::max(n, 1), ImGuiCond_Always);
    ImPlot::SetupAxisLimits(ImAxis_Y1, -2300, 2300, ImPlotCond_Once);
    if (n > 0) {
      if (ui.show_i) {
        ImPlot::PushStyleColor(ImPlotCol_Line, COL_I);
        ImPlot::PlotLine("I", g_xs.data(), s.ti.data(), n);
        ImPlot::PopStyleColor();
      }
      if (ui.show_q) {
        ImPlot::PushStyleColor(ImPlotCol_Line, COL_Q);
        ImPlot::PlotLine("Q", g_xs.data(), s.tq.data(), n);
        ImPlot::PopStyleColor();
      }
      if (ui.show_mag) {
        static std::vector<float> mag;
        mag.resize(n);
        for (int i = 0; i < n; i++) mag[i] = std::hypot(s.ti[i], s.tq[i]);
        ImPlot::PushStyleColor(ImPlotCol_Line, ImVec4(0.3f, 0.9f, 0.4f, 1));
        ImPlot::PlotLine("|z|", g_xs.data(), mag.data(), n);
        ImPlot::PopStyleColor();
      }
    }
    ImPlot::EndPlot();
  }
}

static void draw_polar(Ui& ui, const Dsp::Snapshot& s) {
  ImGui::Text("Показывать:");
  ImGui::SameLine();
  ImGui::RadioButton("после согл. фильтра", &ui.polar_view, 0);
  ImGui::SameLine();
  ImGui::RadioButton("символы после синхр.", &ui.polar_view, 1);
  ImGui::SameLine();
  ImGui::RadioButton("оба", &ui.polar_view, 2);
  ImGui::SameLine();
  ImGui::TextDisabled("(амплитуда нормирована: RMS = 1)");

  if (ImPlot::BeginPlot("##polar", ImVec2(-1, -1), ImPlotFlags_Equal)) {
    ImPlot::SetupAxes("I", "Q");
    ImPlot::SetupAxisLimits(ImAxis_X1, -2.2, 2.2, ImPlotCond_Once);
    ImPlot::SetupAxisLimits(ImAxis_Y1, -2.2, 2.2, ImPlotCond_Once);
    // полярная сетка: окружности и радиальные линии
    ImPlot::PushStyleColor(ImPlotCol_Line, ImVec4(0.5f, 0.5f, 0.5f, 0.6f));
    ImPlot::PushStyleVar(ImPlotStyleVar_LineWeight, 1.0f);
    for (int k = 1; k <= 4; k++) {
      float cx[65], cy[65];
      for (int i = 0; i <= 64; i++) {
        float a = 2.0f * (float)M_PI * i / 64.0f;
        cx[i] = 0.5f * k * std::cos(a);
        cy[i] = 0.5f * k * std::sin(a);
      }
      char lbl[16];
      std::snprintf(lbl, sizeof(lbl), "##ring%d", k);
      ImPlot::PlotLine(lbl, cx, cy, 65);
    }
    for (int k = 0; k < 8; k++) {
      float a = (float)M_PI / 4.0f * k;
      float rx[2] = {0, 2.2f * std::cos(a)}, ry[2] = {0, 2.2f * std::sin(a)};
      char lbl[16];
      std::snprintf(lbl, sizeof(lbl), "##rad%d", k);
      ImPlot::PlotLine(lbl, rx, ry, 2);
    }
    ImPlot::PopStyleVar();
    ImPlot::PopStyleColor();

    ImPlot::PushStyleVar(ImPlotStyleVar_MarkerSize, 2.0f);
    if ((ui.polar_view == 0 || ui.polar_view == 2) && !s.fi.empty()) {
      ImVec4 c(0.3f, 0.55f, 1.0f, 0.35f);
      ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 2.0f, c, IMPLOT_AUTO, c);
      ImPlot::PlotScatter("после MF", s.fi.data(), s.fq.data(), (int)s.fi.size());
    }
    if ((ui.polar_view == 1 || ui.polar_view == 2) && !s.si.empty()) {
      ImVec4 c(0.2f, 0.95f, 0.35f, 0.8f);
      ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 2.5f, c, IMPLOT_AUTO, c);
      ImPlot::PlotScatter("символы", s.si.data(), s.sq.data(), (int)s.si.size());
    }
    ImPlot::PopStyleVar();
    ImPlot::EndPlot();
  }
}

static void draw_waterfall(Ui& ui, const Dsp::Snapshot& s) {
  // только непрерывные палитры (качественные для водопада не подходят)
  std::vector<int> cms;
  for (int i = 0; i < ImPlot::GetColormapCount(); i++)
    if (i >= ImPlotColormap_Viridis) cms.push_back(i);
  int cur = 0;
  for (size_t i = 0; i < cms.size(); i++)
    if (cms[i] == ui.cmap) cur = (int)i;
  ImGui::SetNextItemWidth(150);
  if (ImGui::BeginCombo("палитра", ImPlot::GetColormapName(cms[cur]))) {
    for (size_t i = 0; i < cms.size(); i++)
      if (ImGui::Selectable(ImPlot::GetColormapName(cms[i]), (int)i == cur)) ui.cmap = cms[i];
    ImGui::EndCombo();
  }
  ImGui::SameLine();
  ImGui::SetNextItemWidth(140);
  ImGui::SliderFloat("гамма", &ui.gamma, 0.2f, 3.0f, "%.2f");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(140);
  ImGui::SliderFloat("мин, дБFS", &ui.db_min, -140.0f, -20.0f, "%.0f");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(140);
  ImGui::SliderFloat("макс, дБFS", &ui.db_max, -60.0f, 0.0f, "%.0f");
  if (ui.db_max < ui.db_min + 5) ui.db_max = ui.db_min + 5;

  static std::vector<float> img;
  const int rows = s.wf_rows, cols = s.wf_cols;
  img.resize((size_t)rows * cols);
  const float inv = 1.0f / (ui.db_max - ui.db_min);
  for (size_t i = 0; i < img.size() && i < s.wf.size(); i++) {
    float v = std::min(std::max((s.wf[i] - ui.db_min) * inv, 0.0f), 1.0f);
    img[i] = std::pow(v, ui.gamma);  // гамма-коррекция яркости
  }

  const double half = SAMPLE_RATE / 2e3;  // кГц
  const double row_ms = Dsp::WF_DECIM * 1920.0 / SAMPLE_RATE * 1e3;
  ImPlot::PushColormap(ui.cmap);
  if (ImPlot::BeginPlot("##wf", ImVec2(-1, -1), ImPlotFlags_NoLegend)) {
    ImPlot::SetupAxes("частота, кГц", "время назад, мс", 0, ImPlotAxisFlags_Invert);
    ImPlot::SetupAxisLimits(ImAxis_X1, -half, half, ImPlotCond_Always);
    ImPlot::SetupAxisLimits(ImAxis_Y1, 0, rows * row_ms, ImPlotCond_Always);
    ImPlot::PlotHeatmap("##h", img.data(), rows, cols, 0.0, 1.0, nullptr, ImPlotPoint(-half, 0),
                        ImPlotPoint(half, rows * row_ms));
    ImPlot::EndPlot();
  }
  ImPlot::PopColormap();
}

static void kv(const char* k, const char* fmt, ...) {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::TextUnformatted(k);
  ImGui::TableSetColumnIndex(1);
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  ImGui::TextUnformatted(buf);
}

static const char* state_name(SdrWorker::State s) {
  switch (s) {
    case SdrWorker::Idle: return "остановлено";
    case SdrWorker::Starting: return "запуск...";
    case SdrWorker::Running: return "работает";
    case SdrWorker::Stopping: return "остановка...";
  }
  return "?";
}

static void draw_debug(Ui& ui, const Dsp::Snapshot& s) {
  (void)ui;
  ImGui::BeginChild("dbgl", ImVec2(ImGui::GetContentRegionAvail().x * 0.38f, -1), ImGuiChildFlags_Borders);
  if (ImGui::BeginTable("kv", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
    kv("SDR", "%s", state_name(g_worker.state()));
    kv("MTU, отсчетов", "%u", g_worker.mtu());
    kv("буферов принято", "%.0f", s.st.buffers);
    kv("TX отправлено", "%llu", g_worker.tx_sent());
    kv("TX Failed", "%llu", g_worker.tx_failed());
    kv("ошибок readStream", "%llu", g_worker.read_errors());
    kv("потеряно в DSP", "%.0f", s.st.dropped);
    kv("пик (буфер)", "%d из 2047", s.st.peak_buf);
    kv("пик (период)", "%d из 2047%s", s.st.peak_period, s.st.noise ? "  шум" : "");
    kv("сдвиг частоты", "%+.2f кГц", s.st.f_khz);
    kv("fsync: сдвиг по преамбуле", "%+.3f кГц%s", s.st.eps_khz, s.st.fs_locked ? "" : "  (нет захвата)");
    kv("fsync: качество (1 = идеально)", "%.2f", s.st.fs_metric);
    kv("fsync: преамбул принято", "%.0f", s.st.fs_frames);
    kv("RMS после MF", "%.1f", s.st.rms);
    kv("sync: отсчет в символе", "%.2f", s.st.sync_pos);
    kv("sync: шаг символа", "%.4f отсч.", s.st.sync_step);
    ImGui::EndTable();
  }
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("dbgr", ImVec2(-1, -1), ImGuiChildFlags_Borders);
  if (ImPlot::BeginPlot("Положение отсчета внутри символа (tau mod SPS)", ImVec2(-1, -1), ImPlotFlags_NoLegend)) {
    ImPlot::SetupAxes("символ", "отсчет", 0, 0);
    ImPlot::SetupAxisLimits(ImAxis_Y1, 0, SPS, ImPlotCond_Always);
    ImPlot::SetupAxisLimits(ImAxis_X1, 0, 1000, ImPlotCond_Always);
    if (!s.tau.empty()) {
      ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 2.0f, ImVec4(0.8f, 0.4f, 1, 1), IMPLOT_AUTO, ImVec4(0.8f, 0.4f, 1, 1));
      ImPlot::PlotScatter("tau", s.tau.data(), (int)s.tau.size());
    }
    ImPlot::EndPlot();
  }
  ImGui::EndChild();
}

static void draw_logs(Ui& ui) {
  ImGui::Text("Логи");
  ImGui::SameLine();
  ImGui::Checkbox("автопрокрутка", &ui.autoscroll);
  ImGui::SameLine();
  if (ImGui::Button("очистить")) Logger::get().clear();
  ImGui::BeginChild("logscroll", ImVec2(-1, -1), ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar);
  Logger::get().with_lines([&](std::deque<LogLine>& lines) {
    ImGuiListClipper clip;
    clip.Begin((int)lines.size());
    while (clip.Step()) {
      for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
        const LogLine& l = lines[i];
        ImVec4 c = l.level == 2 ? ImVec4(1, 0.4f, 0.4f, 1) : (l.level == 1 ? ImVec4(1, 0.85f, 0.3f, 1) : ImVec4(0.85f, 0.85f, 0.85f, 1));
        ImGui::PushStyleColor(ImGuiCol_Text, c);
        ImGui::TextUnformatted(l.text.c_str());
        ImGui::PopStyleColor();
      }
    }
  });
  if (ui.autoscroll) ImGui::SetScrollHereY(1.0f);
  ImGui::EndChild();
}

static void draw_side(Ui& ui) {
  const SdrWorker::State st = g_worker.state();
  const bool idle = st == SdrWorker::Idle;

  ImGui::SeparatorText("Запуск");
  const float bw = ImGui::GetContentRegionAvail().x;
  ImGui::BeginDisabled(!idle);
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.55f, 0.2f, 1));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.2f, 0.7f, 0.3f, 1));
  if (ImGui::Button("START", ImVec2(bw, 44))) {
    SdrWorker::Config c;
    c.uri = ui.uri;
    c.is_tx = (ui.mode == 0);
    c.freq1 = ui.freq1_mhz * 1e6;
    c.freq2 = ui.freq2_mhz * 1e6;
    g_dsp.reset();
    g_worker.start(c, &g_params, &g_dsp);
  }
  ImGui::PopStyleColor(2);
  ImGui::EndDisabled();

  ImGui::BeginDisabled(idle || st == SdrWorker::Stopping);
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.65f, 0.15f, 0.15f, 1));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.85f, 0.2f, 0.2f, 1));
  if (ImGui::Button("STOP", ImVec2(bw, 44))) g_worker.request_stop();
  ImGui::PopStyleColor(2);
  ImGui::EndDisabled();

  ImVec4 sc = st == SdrWorker::Running ? ImVec4(0.3f, 1, 0.4f, 1) : (idle ? ImVec4(0.7f, 0.7f, 0.7f, 1) : ImVec4(1, 0.8f, 0.3f, 1));
  ImGui::TextColored(sc, "Статус: %s", state_name(st));

  ImGui::SeparatorText("Режим");
  ImGui::BeginDisabled(!idle);
  ImGui::RadioButton("TX", &ui.mode, 0);
  ImGui::SameLine();
  ImGui::RadioButton("RX", &ui.mode, 1);
  ImGui::EndDisabled();
  if (ui.mode == 0) ImGui::TextDisabled("TX %.0f / RX %.0f МГц", ui.freq1_mhz, ui.freq2_mhz);
  else ImGui::TextDisabled("TX %.0f / RX %.0f МГц", ui.freq2_mhz, ui.freq1_mhz);

  ImGui::SeparatorText("Устройство (iio_info -s)");
  ImGui::BeginDisabled(!idle || g_iio.busy());
  if (ImGui::Button(g_iio.busy() ? "сканирование..." : "Обновить", ImVec2(-1, 0))) g_iio.refresh(ui.iio_path);
  ImGui::EndDisabled();
  if (g_iio.version() != ui.iio_ver_seen) {  // новый результат сканирования
    ui.iio_ver_seen = g_iio.version();
    auto u = g_iio.uris();
    if (!u.empty()) {
      ui.uri_sel = 0;
      std::snprintf(ui.uri, sizeof(ui.uri), "%s", u[0].c_str());
    }
  }
  {
    auto uris = g_iio.uris();
    ImGui::BeginDisabled(!idle);
    ImGui::SetNextItemWidth(-1);
    if (ImGui::BeginCombo("##uris", uris.empty() ? "(устройства не найдены)" : ui.uri)) {
      for (size_t i = 0; i < uris.size(); i++)
        if (ImGui::Selectable(uris[i].c_str(), (int)i == ui.uri_sel)) {
          ui.uri_sel = (int)i;
          std::snprintf(ui.uri, sizeof(ui.uri), "%s", uris[i].c_str());
        }
      ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("##uri", ui.uri, sizeof(ui.uri));
    ImGui::EndDisabled();
  }
  std::string out = g_iio.output();
  ImGui::BeginChild("iio_out", ImVec2(-1, 110), ImGuiChildFlags_Borders, ImGuiWindowFlags_HorizontalScrollbar);
  ImGui::TextUnformatted(out.c_str());
  ImGui::EndChild();

  ImGui::SeparatorText("Мощность и gain (на лету)");
  float rxg = (float)g_params.rx_gain.load();
  if (ImGui::SliderFloat("RX gain, дБ", &rxg, 0.0f, 73.0f, "%.0f")) g_params.rx_gain = rxg;
  float txg = (float)g_params.tx_gain.load();
  if (ImGui::SliderFloat("TX мощность, дБ", &txg, -89.0f, 0.0f, "%.0f")) g_params.tx_gain = txg;
  int amp = g_params.tx_amp.load();
  if (ImGui::SliderInt("TX амплитуда", &amp, 100, 2047)) g_params.tx_amp = amp;
  int mod = g_params.mod.load();
  if (ImGui::RadioButton("BPSK", &mod, 0)) g_params.mod = mod;
  ImGui::SameLine();
  if (ImGui::RadioButton("QPSK", &mod, 1)) g_params.mod = mod;
  bool txe = g_params.tx_enabled.load();
  if (ImGui::Checkbox("передавать", &txe)) g_params.tx_enabled = txe;
  ImGui::SameLine();
  bool sv = g_params.save_files.load();
  if (ImGui::Checkbox("писать .pcm", &sv)) g_params.save_files = sv;

  ImGui::SeparatorText("Частотная синхронизация");
  bool fon = g_params.fsync_enabled.load();
  if (ImGui::Checkbox("коррекция включена", &fon)) g_params.fsync_enabled = fon;
  ImGui::TextDisabled("оценка по преамбуле, см. вкладку \"Отладка\"");

  ImGui::SeparatorText("Символьная синхронизация");
  bool son = g_params.sync_enabled.load();
  if (ImGui::Checkbox("включена", &son)) g_params.sync_enabled = son;
  float bl = (float)g_params.bloop.load();
  if (ImGui::SliderFloat("BLOOP", &bl, 0.001f, 0.1f, "%.3f", ImGuiSliderFlags_Logarithmic)) g_params.bloop = bl;
  float ze = (float)g_params.zeta.load();
  if (ImGui::SliderFloat("ZETA", &ze, 0.3f, 5.0f, "%.2f")) g_params.zeta = ze;
  float gd = (float)g_params.gd.load();
  if (ImGui::SliderFloat("GD", &gd, 0.1f, 4.0f, "%.2f")) g_params.gd = gd;
  if (ImGui::Button("сброс", ImVec2(-1, 0))) {
    g_params.bloop = Params::BLOOP0;
    g_params.zeta = Params::ZETA0;
    g_params.gd = Params::GD0;
  }

  ImGui::SeparatorText("Частоты, МГц");
  ImGui::BeginDisabled(!idle);
  ImGui::SetNextItemWidth(-1);
  ImGui::InputFloat("freq1", &ui.freq1_mhz, 1.0f, 10.0f, "%.1f");
  ImGui::SetNextItemWidth(-1);
  ImGui::InputFloat("freq2", &ui.freq2_mhz, 1.0f, 10.0f, "%.1f");
  ImGui::InputText("iio_info", ui.iio_path, sizeof(ui.iio_path));
  ImGui::EndDisabled();
}

static void load_font(ImGuiIO& io, float px) {
  // стандартный шрифт ImGui без кириллицы, поэтому берем системный
  const char* paths[] = {"/System/Library/Fonts/Supplemental/Arial.ttf", "/Library/Fonts/Arial Unicode.ttf",
                         "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
                         "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"};
  for (const char* p : paths) {
    if (FILE* f = std::fopen(p, "rb")) {
      std::fclose(f);
      if (io.Fonts->AddFontFromFileTTF(p, px, nullptr, io.Fonts->GetGlyphRangesCyrillic())) return;
    }
  }
  io.Fonts->AddFontDefault();
}

int run_gui() {
  SoapySDR_registerLogHandler(soapy_log);
  g_dsp.set_params(&g_params);
  g_dsp.start();

  if (!glfwInit()) return 1;
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
  GLFWwindow* window = glfwCreateWindow(1400, 860, "SDR Pluto", nullptr, nullptr);
  if (!window) return 1;
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImPlot::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.IniFilename = nullptr;
  float xs = 1.0f, ys = 1.0f;
  glfwGetWindowContentScale(window, &xs, &ys);
  load_font(io, 16.0f * xs);
  io.FontGlobalScale = 1.0f / xs;  // четкий шрифт на Retina
  ImGui::StyleColorsDark();
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 150");

  Ui ui;
  Dsp::Snapshot snap;
  g_iio.refresh(ui.iio_path);
  LOGI("SDR GUI запущен. Нажми Обновить для iio_info, затем START.");

  while (!glfwWindowShouldClose(window)) {
    glfwPollEvents();
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    g_worker.join();  // если поток уже завершился, забираем его (мгновенно)
    g_dsp.snapshot(snap, (size_t)ui.time_n, 4000, 2000);

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::Begin("root", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);
    const ImVec2 origin = ImGui::GetCursorPos();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float side_w = std::min(360.0f, avail.x * 0.3f);
    const float left_w = avail.x - side_w - gap;
    const float plot_h = avail.y * 0.62f;

    ImGui::BeginChild("plots", ImVec2(left_w, plot_h), ImGuiChildFlags_Borders);
    if (ImGui::BeginTabBar("tabs")) {
      if (ImGui::BeginTabItem("Время")) {
        draw_time(ui, snap);
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Полярный")) {
        draw_polar(ui, snap);
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Водопад")) {
        draw_waterfall(ui, snap);
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Отладка")) {
        draw_debug(ui, snap);
        ImGui::EndTabItem();
      }
      ImGui::EndTabBar();
    }
    ImGui::EndChild();

    ImGui::BeginChild("logs", ImVec2(left_w, avail.y - plot_h - ImGui::GetStyle().ItemSpacing.y), ImGuiChildFlags_Borders);
    draw_logs(ui);
    ImGui::EndChild();

    ImGui::SetCursorPos(ImVec2(origin.x + left_w + gap, origin.y));
    ImGui::BeginChild("side", ImVec2(side_w, avail.y), ImGuiChildFlags_Borders);
    draw_side(ui);
    ImGui::EndChild();

    ImGui::End();

    ImGui::Render();
    int w, h;
    glfwGetFramebufferSize(window, &w, &h);
    glViewport(0, 0, w, h);
    glClearColor(0.08f, 0.08f, 0.09f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window);
  }

  g_worker.request_stop();
  g_worker.join_blocking();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext();
  ImGui::DestroyContext();
  glfwDestroyWindow(window);
  glfwTerminate();
  return 0;
}

int main() {
  return run_gui();
}