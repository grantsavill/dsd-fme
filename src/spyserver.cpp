/*-------------------------------------------------------------------------------
 * spyserver.cpp
 * Native SpyServer (v2.0.1700) single-channel IQ client + FM demodulator for DSD-FME
 *
 * Uses POSIX sockets + pthreads directly (no external SpyServer/Airspy library).
 * Plugs into audio_in_type == 3 via dispatch in rtl_sdr_fm.cpp.
 *-----------------------------------------------------------------------------*/

#include "dsd.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <vector>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

// SpyServer wire protocol v2.0.1700
constexpr uint32_t SPYSERVER_PROTOCOL_VERSION = (2u << 24) | (0u << 16) | 1700u;
constexpr uint32_t SPYSERVER_MAX_BODY_SIZE = 8u * 1024u * 1024u;
constexpr size_t SPYSERVER_HDR_SIZE = 20u;
constexpr int SPYSERVER_TIMEOUT_MS = 5000;
constexpr int SPYSERVER_RETRY_MS = 10000;

constexpr uint32_t CMD_HELLO = 0u;
constexpr uint32_t CMD_SET_SETTING = 2u;

constexpr uint32_t SETTING_STREAMING_MODE = 0u;
constexpr uint32_t SETTING_STREAMING_ENABLED = 1u;
constexpr uint32_t SETTING_GAIN = 2u;
constexpr uint32_t SETTING_IQ_FORMAT = 100u;
constexpr uint32_t SETTING_IQ_FREQUENCY = 101u;
constexpr uint32_t SETTING_IQ_DECIMATION = 102u;
constexpr uint32_t SETTING_IQ_DIGITAL_GAIN = 103u;
constexpr uint32_t SETTING_FFT_FORMAT = 200u;
constexpr uint32_t SETTING_FFT_FREQUENCY = 201u;
constexpr uint32_t SETTING_FFT_DECIMATION = 202u;
constexpr uint32_t SETTING_FFT_DB_OFFSET = 203u;
constexpr uint32_t SETTING_FFT_DB_RANGE = 204u;
constexpr uint32_t SETTING_FFT_DISPLAY_PIXELS = 205u;

constexpr uint32_t STREAM_MODE_IQ_ONLY = 1u;
constexpr uint32_t STREAM_MODE_FFT_IQ = 5u;

constexpr uint32_t FMT_UINT8 = 1u;
constexpr uint32_t FMT_INT16 = 2u;
constexpr uint32_t FMT_INT24 = 3u;
constexpr uint32_t FMT_FLOAT = 4u;

constexpr uint32_t MSG_DEVICE_INFO = 0u;
constexpr uint32_t MSG_CLIENT_SYNC = 1u;
constexpr uint32_t MSG_UINT8_IQ = 100u;
constexpr uint32_t MSG_INT16_IQ = 101u;
constexpr uint32_t MSG_INT24_IQ = 102u;
constexpr uint32_t MSG_FLOAT_IQ = 103u;
constexpr uint32_t MSG_UINT8_FFT = 301u;

// FFT spectrum & SNR constants
constexpr uint32_t FFT_DISPLAY_PIXELS = 8192u;
constexpr uint32_t FFT_DB_RANGE = 120u;
constexpr size_t FFT_MAX_BINS = 32768u;
constexpr uint32_t FFT_MAX_SEGS = 64u;
constexpr int64_t FFT_STALE_MS = 2000;

// DSP constants
constexpr int IQ_FIR_TAPS = 255;
constexpr int AUD_FIR_TAPS = 63;
constexpr double TARGET_AUDIO_RATE = 48000.0;
constexpr size_t RING_CAPACITY = 65536u; // power of 2
constexpr size_t RING_MASK = RING_CAPACITY - 1u;

struct DeviceInfo {
    uint32_t deviceType;
    uint32_t deviceSerial;
    uint32_t maxSampleRate;
    uint32_t maxBandwidth;
    uint32_t decimStages;
    uint32_t gainStages;
    uint32_t maxGainIdx;
    uint32_t minFreq;
    uint32_t maxFreq;
    uint32_t resolution;
    uint32_t minIqDecim;
    uint32_t forcedIqFormat;
};

struct ClientSync {
    uint32_t canControl;
    uint32_t gain;
    uint32_t devCenter;
    uint32_t iqCenter;
    uint32_t fftCenter;
    uint32_t minIqCenter;
    uint32_t maxIqCenter;
    uint32_t minFftCenter;
    uint32_t maxFftCenter;
};

// Connection & protocol state
std::atomic<int> g_sock(-1);
int g_started = 0;
pthread_t g_rx_thread;
pthread_mutex_t g_tx_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t g_state_mutex = PTHREAD_MUTEX_INITIALIZER;

char g_cfg_host[1024] = {0};
int g_cfg_port = 5555;
int g_cfg_init_gain = -1;
int g_init_gain_applied = 0;
int g_cfg_ncurses = 0;

std::atomic<int> g_stop(0);
std::atomic<int> g_disconnected(0);
std::atomic<int> g_reset_dsp(0);
std::atomic<long int> g_rms(0);
std::atomic<uint64_t> g_rx_bytes_total(0);
std::atomic<int> g_rx_rate_reset(1);
std::atomic<int> g_latency_ms(-1);
std::atomic<int64_t> g_sync_req_us(0);
std::atomic<uint32_t> g_iq_drops(0);
std::atomic<int64_t> g_iq_seq_ignore_until_ms(0);
std::atomic<int> g_initial_connect(0);
std::atomic<int> g_retrying(0);
std::atomic<int> g_retry_now_req(0);
std::atomic<int64_t> g_next_retry_ms(0);
std::atomic<int> g_reconnect_sync_opts(0);

DeviceInfo g_dev = {};
ClientSync g_sync = {};
uint32_t g_iq_fmt = FMT_INT16;
uint32_t g_iq_decim = 0;
double g_fs_iq = 48000.0;
int g_bw_hz = 8000;
int g_digital_gain_db = 0;
int g_applied_gain = -1;
std::atomic<int> g_warned_ro_tune(0);
int g_fft_anchor_mode = 0;
int g_fft_stream_active = 0;
uint32_t g_anchor_center_freq = 0;
uint32_t g_tracked_dev_center = 0;
uint32_t g_csv_center_cfg = 0;
uint32_t g_csv_span_cfg = 0;
std::vector<uint32_t> g_csv_freqs;
uint32_t g_last_req_freq = 0;
std::atomic<int> g_regained_ctrl(0);
std::atomic<int> g_ambe_reprobe_left(0);
std::atomic<int64_t> g_ambe_reprobe_at_ms(0);
std::atomic<int> g_has_error(0);
std::atomic<int> g_oor_muted(0);
char g_error_msg[128] = {0};

// Live FFT spectrum & SNR state
pthread_mutex_t g_fft_mutex = PTHREAD_MUTEX_INITIALIZER;
float g_fft_bins[FFT_MAX_BINS] = {};
float g_fft_fast[FFT_MAX_BINS] = {};
float g_fft_local_floor[FFT_MAX_BINS] = {};
int16_t g_fft_snr_disp[FFT_MAX_BINS];
int16_t g_fft_snr_fast[FFT_MAX_BINS];
float g_fft_seg_floor[FFT_MAX_SEGS] = {};
uint32_t g_fft_num_segs = 0;
uint32_t g_fft_count = 0;
uint32_t g_fft_center_hz = 0;
uint32_t g_fft_span_hz = 0;
int64_t g_fft_last_ms = 0;
std::atomic<int> g_cur_snr_db(-1);
std::atomic<int> g_cur_fast_snr_db(-1);
std::atomic<int64_t> g_fft_holdoff_until_ms(0);
std::atomic<int64_t> g_fft_retune_ms(0);

static void update_oor_muted_locked(void)
{
    int oor = (g_sync.canControl == 0 &&
               g_sync.minIqCenter > 0 &&
               g_sync.maxIqCenter > g_sync.minIqCenter &&
               g_last_req_freq > 0 &&
               (g_last_req_freq < g_sync.minIqCenter ||
                g_last_req_freq > g_sync.maxIqCenter))
                  ? 1
                  : 0;
    g_oor_muted.store(oor, std::memory_order_release);
}

static bool compute_cluster_center_locked(uint32_t target_freq, uint32_t max_bw,
                                          uint32_t *center_out, int *count_out)
{
    if (max_bw <= 100000u || g_csv_freqs.empty()) {
        return false;
    }
    uint32_t half_bw = (max_bw / 2u) - 50000u;
    uint32_t usable_bw = half_bw * 2u;
    uint32_t anchor_target = (target_freq > 0u) ? target_freq : g_csv_freqs[0];
    size_t n = g_csv_freqs.size();
    int best_count = 0;
    uint32_t best_span = UINT32_MAX;
    uint32_t best_dist = UINT32_MAX;
    uint32_t best_center = 0u;
    size_t j = 0;
    for (size_t i = 0; i < n; i++) {
        if (j < i) j = i;
        while (j < n) {
            uint32_t lo = g_csv_freqs[i];
            uint32_t hi = g_csv_freqs[j];
            if (anchor_target < lo) lo = anchor_target;
            if (anchor_target > hi) hi = anchor_target;
            if ((hi - lo) <= usable_bw) {
                int cnt = (int)(j - i + 1u);
                uint32_t span = hi - lo;
                uint32_t mid = lo + span / 2u;
                uint32_t dist = (mid > anchor_target) ? (mid - anchor_target) : (anchor_target - mid);
                if (cnt > best_count ||
                    (cnt == best_count && span < best_span) ||
                    (cnt == best_count && span == best_span && dist < best_dist)) {
                    best_count = cnt;
                    best_span = span;
                    best_dist = dist;
                    best_center = mid;
                }
                j++;
            } else {
                break;
            }
        }
    }
    if (best_count >= 2 && best_center > 0u) {
        if (center_out) *center_out = best_center;
        if (count_out) *count_out = best_count;
        return true;
    }
    return false;
}

static void set_spyserver_error(const char *msg)
{
    pthread_mutex_lock(&g_state_mutex);
    snprintf(g_error_msg, sizeof(g_error_msg), "%s", msg ? msg : "Unknown error");
    pthread_mutex_unlock(&g_state_mutex);
    g_has_error.store(1, std::memory_order_release);
}

// Bounded PCM ring buffer (48 kHz int16_t)
int16_t g_ring[RING_CAPACITY];
size_t g_ring_r = 0;
size_t g_ring_w = 0;
size_t g_ring_count = 0;
pthread_mutex_t g_ring_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t g_ring_cond = PTHREAD_COND_INITIALIZER;

// DSP state (owned exclusively by g_rx_thread once started)
float g_iq_fir_taps[IQ_FIR_TAPS];
float g_iq_hist_i[IQ_FIR_TAPS];
float g_iq_hist_q[IQ_FIR_TAPS];
int g_iq_hist_idx = 0;

float g_fm_prev_i = 0.0f;
float g_fm_prev_q = 0.0f;

float g_aud_fir_taps[AUD_FIR_TAPS];
float g_aud_hist[AUD_FIR_TAPS];
int g_aud_hist_idx = 0;

float g_resamp_y[4] = {0.0f, 0.0f, 0.0f, 0.0f};
double g_resamp_phase = 0.0;
double g_resamp_step = 1.0;

long int g_prev_rms = 0;

// Auto digital gain state for uint8 mode
int g_agc_samples = 0;
int g_agc_window = 12000;
float g_agc_peak = 0.0f;

// Baseband IQ AFC state
std::atomic<int> g_afc_enabled(1);
std::atomic<int> g_afc_cache_enabled(1);
std::atomic<int> g_afc_reset(0);
std::atomic<int> g_afc_hz_disp(0);
std::atomic<uint32_t> g_afc_target_freq(0);

constexpr size_t AFC_CACHE_SIZE = 128u;
struct AfcCacheEntry {
    uint32_t freq_hz;
    double afc_hz;
    uint64_t stamp;
};
AfcCacheEntry g_afc_cache[AFC_CACHE_SIZE] = {};
uint64_t g_afc_cache_stamp = 0;
uint32_t g_afc_active_freq = 0;
bool g_afc_has_lock = false;
int g_afc_stage = 0; // 0=fast acquire, 1=fine-tune, 2=locked hold
int g_afc_settle_cnt = 0;
size_t g_afc_holdoff = 0;

double g_afc_hz = 0.0;
double g_afc_phase = 0.0;
double g_afc_cr_sum = 0.0;
double g_afc_cj_sum = 0.0;
double g_afc_p_sum = 0.0;
double g_afc_p2_sum = 0.0;
size_t g_afc_n = 0;
size_t g_afc_window = 3900u;
size_t g_afc_track_window = 39000u;

static void afc_cache_clear(void)
{
    memset(g_afc_cache, 0, sizeof(g_afc_cache));
    g_afc_cache_stamp = 0;
}

static void afc_cache_save(uint32_t freq_hz, double hz)
{
    if (freq_hz == 0) {
        return;
    }
    size_t victim = 0;
    uint64_t oldest = g_afc_cache[0].stamp;
    for (size_t i = 0; i < AFC_CACHE_SIZE; i++) {
        if (g_afc_cache[i].freq_hz == freq_hz) {
            g_afc_cache[i].afc_hz = hz;
            g_afc_cache[i].stamp = ++g_afc_cache_stamp;
            return;
        }
        if (g_afc_cache[i].freq_hz == 0) {
            victim = i;
            break;
        }
        if (g_afc_cache[i].stamp < oldest) {
            oldest = g_afc_cache[i].stamp;
            victim = i;
        }
    }
    g_afc_cache[victim].freq_hz = freq_hz;
    g_afc_cache[victim].afc_hz = hz;
    g_afc_cache[victim].stamp = ++g_afc_cache_stamp;
}

static bool afc_cache_lookup(uint32_t freq_hz, double *hz_out)
{
    if (freq_hz == 0) {
        return false;
    }
    for (size_t i = 0; i < AFC_CACHE_SIZE; i++) {
        if (g_afc_cache[i].freq_hz == freq_hz) {
            g_afc_cache[i].stamp = ++g_afc_cache_stamp;
            if (hz_out) {
                *hz_out = g_afc_cache[i].afc_hz;
            }
            return true;
        }
    }
    return false;
}

static inline uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void write_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline int32_t read_i24_le(const uint8_t *p)
{
    int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
    if (v & 0x00800000) {
        v |= ~0x00FFFFFF;
    }
    return v;
}

static inline float read_f32_le(const uint8_t *p)
{
    uint32_t bits = read_u32_le(p);
    float f = 0.0f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

static const char *device_type_name(uint32_t t)
{
    switch (t) {
        case 1: return "Airspy R2 / Mini";
        case 2: return "Airspy HF+";
        case 3: return "RTL-SDR";
        default: return "Unknown SDR";
    }
}

static const char *iq_fmt_name(uint32_t f)
{
    switch (f) {
        case FMT_UINT8: return "uint8";
        case FMT_INT16: return "int16";
        case FMT_INT24: return "int24";
        case FMT_FLOAT: return "float32";
        default: return "unknown";
    }
}

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static int wait_socket(int sock, short events, int64_t deadline)
{
    struct pollfd pfd;
    pfd.fd = sock;
    pfd.events = events;
    pfd.revents = 0;

    while (!exitflag && !g_stop.load(std::memory_order_relaxed)) {
        int timeout = 100;
        if (deadline >= 0) {
            int64_t rem = deadline - now_ms();
            if (rem <= 0) {
                errno = ETIMEDOUT;
                return -1;
            }
            if (rem < timeout) {
                timeout = (int)rem;
            }
        }
        int r = poll(&pfd, 1, timeout);
        if (r > 0) {
            return 0;
        }
        if (r < 0 && errno != EINTR) {
            return -1;
        }
    }
    errno = EINTR;
    return -1;
}

static int send_all_fd(int sock, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    int64_t deadline = now_ms() + SPYSERVER_TIMEOUT_MS;
    while (sent < len) {
        if (wait_socket(sock, POLLOUT, deadline) < 0) {
            break;
        }
        ssize_t n = send(sock, buf + sent, len - sent, MSG_NOSIGNAL);
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        }
        if (n <= 0) {
            break;
        }
        sent += (size_t)n;
    }
    return (sent == len) ? 0 : -1;
}

static int send_all(const uint8_t *buf, size_t len)
{
    pthread_mutex_lock(&g_tx_mutex);
    int sock = g_sock.load(std::memory_order_acquire);
    if (sock < 0) {
        pthread_mutex_unlock(&g_tx_mutex);
        return -1;
    }

    int rc = send_all_fd(sock, buf, len);
    if (rc < 0) {
        shutdown(sock, SHUT_RDWR);
    }
    pthread_mutex_unlock(&g_tx_mutex);
    return rc;
}

// Returns: 0 on success, -1 on timeout, -2 on peer EOF/reset, -3 on other error/interrupt
static int recv_all(int sock, uint8_t *buf, size_t len, int64_t deadline)
{
    size_t got = 0;
    while (got < len) {
        if (wait_socket(sock, POLLIN, deadline) < 0) {
            return (errno == ETIMEDOUT) ? -1 : -3;
        }
        ssize_t n = recv(sock, buf + got, len - got, 0);
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        }
        if (n == 0) {
            return -2;
        }
        if (n < 0) {
            return (errno == ECONNRESET || errno == EPIPE) ? -2 : -3;
        }
        got += (size_t)n;
    }
    return 0;
}

static void send_stop_streaming_best_effort(void)
{
    uint8_t pkt[16];
    write_u32_le(pkt + 0, CMD_SET_SETTING);
    write_u32_le(pkt + 4, 8u);
    write_u32_le(pkt + 8, SETTING_STREAMING_ENABLED);
    write_u32_le(pkt + 12, 0u);

    pthread_mutex_lock(&g_tx_mutex);
    int sock = g_sock.load(std::memory_order_acquire);
    if (sock >= 0) {
        (void)send(sock, pkt, sizeof(pkt), MSG_NOSIGNAL);
    }
    pthread_mutex_unlock(&g_tx_mutex);
}

static int send_hello_fd(int sock, const char *name)
{
    size_t nlen = strlen(name);
    uint32_t body_size = (uint32_t)(4 + nlen);
    std::vector<uint8_t> pkt(8 + body_size);
    write_u32_le(pkt.data() + 0, CMD_HELLO);
    write_u32_le(pkt.data() + 4, body_size);
    write_u32_le(pkt.data() + 8, SPYSERVER_PROTOCOL_VERSION);
    memcpy(pkt.data() + 12, name, nlen);
    return send_all_fd(sock, pkt.data(), pkt.size());
}

static int send_set_setting_fd(int sock, uint32_t setting, uint32_t value)
{
    uint8_t pkt[16];
    write_u32_le(pkt + 0, CMD_SET_SETTING);
    write_u32_le(pkt + 4, 8u);
    write_u32_le(pkt + 8, setting);
    write_u32_le(pkt + 12, value);
    return send_all_fd(sock, pkt, sizeof(pkt));
}

static int send_set_setting(uint32_t setting, uint32_t value)
{
    uint8_t pkt[16];
    write_u32_le(pkt + 0, CMD_SET_SETTING);
    write_u32_le(pkt + 4, 8u);
    write_u32_le(pkt + 8, setting);
    write_u32_le(pkt + 12, value);
    bool track_rtt = (setting == SETTING_IQ_FREQUENCY || setting == SETTING_FFT_FREQUENCY || setting == SETTING_GAIN);
    int64_t t_now = 0;
    bool armed = false;
    if (track_rtt) {
        t_now = now_us();
        int64_t cur = g_sync_req_us.load(std::memory_order_acquire);
        if (cur == 0 || (t_now - cur) >= 5000000LL) {
            armed = g_sync_req_us.compare_exchange_strong(cur, t_now, std::memory_order_acq_rel);
        }
    }
    int rc = send_all(pkt, sizeof(pkt));
    if (rc < 0 && armed) {
        int64_t exp = t_now;
        g_sync_req_us.compare_exchange_strong(exp, 0, std::memory_order_acq_rel);
    }
    return rc;
}

static void parse_device_info(const uint8_t *body)
{
    pthread_mutex_lock(&g_state_mutex);
    g_dev.deviceType = read_u32_le(body + 0);
    g_dev.deviceSerial = read_u32_le(body + 4);
    g_dev.maxSampleRate = read_u32_le(body + 8);
    g_dev.maxBandwidth = read_u32_le(body + 12);
    g_dev.decimStages = read_u32_le(body + 16);
    g_dev.gainStages = read_u32_le(body + 20);
    g_dev.maxGainIdx = read_u32_le(body + 24);
    g_dev.minFreq = read_u32_le(body + 28);
    g_dev.maxFreq = read_u32_le(body + 32);
    g_dev.resolution = read_u32_le(body + 36);
    g_dev.minIqDecim = read_u32_le(body + 40);
    g_dev.forcedIqFormat = read_u32_le(body + 44);
    pthread_mutex_unlock(&g_state_mutex);
}

static void parse_client_sync(const uint8_t *body, bool allow_regain = false)
{
    pthread_mutex_lock(&g_state_mutex);
    uint32_t prev_ctrl = g_sync.canControl;
    g_sync.canControl = read_u32_le(body + 0);
    g_sync.gain = read_u32_le(body + 4);
    g_sync.devCenter = read_u32_le(body + 8);
    g_sync.iqCenter = read_u32_le(body + 12);
    g_sync.fftCenter = read_u32_le(body + 16);
    g_sync.minIqCenter = read_u32_le(body + 20);
    g_sync.maxIqCenter = read_u32_le(body + 24);
    g_sync.minFftCenter = read_u32_le(body + 28);
    g_sync.maxFftCenter = read_u32_le(body + 32);
    if (allow_regain && prev_ctrl == 0 && g_sync.canControl != 0) {
        g_regained_ctrl.store(1, std::memory_order_release);
    }
    if (g_sync.canControl == 0) {
        g_tracked_dev_center = g_sync.devCenter;
    } else if (!g_fft_anchor_mode) {
        bool stale_center = false;
        if (g_last_req_freq > 0) {
            uint32_t iq_diff = (g_sync.iqCenter > g_last_req_freq)
                                   ? (g_sync.iqCenter - g_last_req_freq)
                                   : (g_last_req_freq - g_sync.iqCenter);
            if (iq_diff > 100u) {
                stale_center = true;
            } else if (g_dev.maxBandwidth > 0) {
                uint32_t dev_diff = (g_sync.devCenter > g_last_req_freq)
                                        ? (g_sync.devCenter - g_last_req_freq)
                                        : (g_last_req_freq - g_sync.devCenter);
                if (dev_diff > g_dev.maxBandwidth / 2u) {
                    stale_center = true;
                }
            }
        }
        if (!stale_center) {
            g_tracked_dev_center = g_sync.devCenter;
        }
    }
    update_oor_muted_locked();
    pthread_mutex_unlock(&g_state_mutex);
}

static int connect_tcp(const char *host, int port, bool quiet, const char **err_out)
{
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    char portstr[16];
    int sock = -1;

    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    snprintf(portstr, sizeof(portstr), "%d", port);

    if (getaddrinfo(host, portstr, &hints, &res) != 0) {
        if (!quiet) {
            fprintf(stderr, "SpyServer: failed to resolve %s:%d\n", host, port);
        }
        if (err_out) *err_out = "Failed to resolve host";
        return -1;
    }

    for (struct addrinfo *ai = res; ai != NULL && !exitflag && !g_stop.load(std::memory_order_relaxed); ai = ai->ai_next) {
        sock = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (sock < 0) {
            continue;
        }
        int flags = fcntl(sock, F_GETFL, 0);
        if (flags < 0 || fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
            close(sock);
            sock = -1;
            continue;
        }
        g_latency_ms.store(-1, std::memory_order_release);
        int64_t t0_us = now_us();
        int r = connect(sock, ai->ai_addr, ai->ai_addrlen);
        if (r < 0 && errno == EINPROGRESS &&
            wait_socket(sock, POLLOUT, now_ms() + SPYSERVER_TIMEOUT_MS) == 0) {
            int err = 0;
            socklen_t elen = sizeof(err);
            if (getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &elen) == 0 && err == 0) {
                r = 0;
            }
        }
        if (r == 0 && !exitflag && !g_stop.load(std::memory_order_relaxed)) {
            int64_t dt_us = now_us() - t0_us;
            int rtt_ms = (dt_us > 0) ? (int)((dt_us + 500) / 1000) : 0;
            if (rtt_ms > 9999) rtt_ms = 9999;
            g_latency_ms.store(rtt_ms, std::memory_order_release);
            int one = 1;
            setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
            setsockopt(sock, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
            break;
        }
        close(sock);
        sock = -1;
    }

    freeaddrinfo(res);
    if (sock < 0) {
        if (!quiet) {
            fprintf(stderr, "SpyServer: failed to connect to %s:%d\n", host, port);
        }
        if (err_out) *err_out = "Connection failed or timed out";
    }
    return sock;
}

// Modified Bessel function I0 for Kaiser window design
static double bessel_i0(double x)
{
    double sum = 1.0;
    double term = 1.0;
    double half_x = 0.5 * x;
    double half_x2 = half_x * half_x;
    for (int k = 1; k < 30; k++) {
        term *= half_x2 / ((double)k * (double)k);
        sum += term;
        if (term < 1e-12 * sum) {
            break;
        }
    }
    return sum;
}

static void design_kaiser_lpf(float *taps, int num_taps, double fc_hz, double fs_hz, double beta)
{
    int mid = (num_taps - 1) / 2;
    double fc_norm = fc_hz / fs_hz;
    if (fc_norm > 0.49) fc_norm = 0.49;
    if (fc_norm < 0.001) fc_norm = 0.001;

    double denom = bessel_i0(beta);
    double sum = 0.0;
    for (int n = 0; n < num_taps; n++) {
        double m = (double)(n - mid);
        double sinc = (n == mid) ? (2.0 * fc_norm) : (sin(2.0 * M_PI * fc_norm * m) / (M_PI * m));
        double r = (double)(n - mid) / (double)mid;
        double arg = 1.0 - r * r;
        double win = (arg > 0.0) ? (bessel_i0(beta * sqrt(arg)) / denom) : (1.0 / denom);
        double h = sinc * win;
        taps[n] = (float)h;
        sum += h;
    }
    if (sum != 0.0) {
        for (int n = 0; n < num_taps; n++) {
            taps[n] = (float)((double)taps[n] / sum);
        }
    }
}

static void reset_dsp_state(void)
{
    memset(g_iq_hist_i, 0, sizeof(g_iq_hist_i));
    memset(g_iq_hist_q, 0, sizeof(g_iq_hist_q));
    g_iq_hist_idx = 0;
    g_fm_prev_i = 0.0f;
    g_fm_prev_q = 0.0f;
    memset(g_aud_hist, 0, sizeof(g_aud_hist));
    g_aud_hist_idx = 0;
    g_resamp_y[0] = g_resamp_y[1] = g_resamp_y[2] = g_resamp_y[3] = 0.0f;
    g_resamp_phase = 0.0;
    g_prev_rms = 0;
    g_rms.store(0, std::memory_order_relaxed);
    g_agc_samples = 0;
    g_agc_peak = 0.0f;
    g_afc_cr_sum = 0.0;
    g_afc_cj_sum = 0.0;
    g_afc_p_sum = 0.0;
    g_afc_p2_sum = 0.0;
    g_afc_n = 0;
}

static void init_dsp(double fs_iq, int bw_hz)
{
    double fc_iq = fmin(0.45 * fs_iq, 0.5 * (double)bw_hz);
    design_kaiser_lpf(g_iq_fir_taps, IQ_FIR_TAPS, fc_iq, fs_iq, 5.5);

    double fc_aud = fmin(20000.0, fmax(6000.0, (double)bw_hz * 0.9));
    if (fc_aud > 0.45 * fs_iq) {
        fc_aud = 0.45 * fs_iq;
    }
    design_kaiser_lpf(g_aud_fir_taps, AUD_FIR_TAPS, fc_aud, fs_iq, 5.0);

    g_resamp_step = fs_iq / TARGET_AUDIO_RATE;
    g_agc_window = (int)(fs_iq * 0.25);
    if (g_agc_window < 1024) g_agc_window = 1024;
    g_afc_window = (size_t)(fs_iq * 0.05);
    if (g_afc_window < 256u) g_afc_window = 256u;
    g_afc_track_window = (size_t)(fs_iq * 0.50);
    if (g_afc_track_window < 2560u) g_afc_track_window = 2560u;
    g_afc_hz = 0.0;
    g_afc_phase = 0.0;
    g_afc_active_freq = 0;
    g_afc_has_lock = false;
    g_afc_stage = 0;
    g_afc_settle_cnt = 0;
    g_afc_holdoff = 0;
    afc_cache_clear();
    g_afc_hz_disp.store(0, std::memory_order_relaxed);
    reset_dsp_state();
}

static inline void ring_push_sample(int16_t s)
{
    g_ring[g_ring_w] = s;
    g_ring_w = (g_ring_w + 1u) & RING_MASK;
    if (g_ring_count == RING_CAPACITY) {
        // Drop oldest sample to cap latency
        g_ring_r = (g_ring_r + 1u) & RING_MASK;
    } else {
        g_ring_count++;
    }
}

static inline float catmull_rom(float y0, float y1, float y2, float y3, float t)
{
    float t2 = t * t;
    float t3 = t2 * t;
    return 0.5f * ((2.0f * y1) +
                   (-y0 + y2) * t +
                   (2.0f * y0 - 5.0f * y1 + 4.0f * y2 - y3) * t2 +
                   (-y0 + 3.0f * y1 - 3.0f * y2 + y3) * t3);
}

static void clear_fft_state_locked(void)
{
    memset(g_fft_bins, 0, sizeof(g_fft_bins));
    memset(g_fft_fast, 0, sizeof(g_fft_fast));
    memset(g_fft_local_floor, 0, sizeof(g_fft_local_floor));
    memset(g_fft_seg_floor, 0, sizeof(g_fft_seg_floor));
    for (uint32_t i = 0; i < FFT_MAX_BINS; i++) {
        g_fft_snr_disp[i] = -1;
        g_fft_snr_fast[i] = -1;
    }
    g_fft_num_segs = 0;
    g_fft_count = 0;
    g_fft_center_hz = 0;
    g_fft_span_hz = 0;
    g_fft_last_ms = 0;
    g_cur_snr_db.store(-1, std::memory_order_relaxed);
    g_cur_fast_snr_db.store(-1, std::memory_order_relaxed);
}

static void clear_fft_state(void)
{
    pthread_mutex_lock(&g_fft_mutex);
    clear_fft_state_locked();
    pthread_mutex_unlock(&g_fft_mutex);
}

static void begin_fft_retune_holdoff(void)
{
    int64_t t = now_ms();
    pthread_mutex_lock(&g_fft_mutex);
    clear_fft_state_locked();
    g_fft_retune_ms.store(t, std::memory_order_release);
    g_fft_holdoff_until_ms.store(t + 80, std::memory_order_release);
    pthread_mutex_unlock(&g_fft_mutex);
}

static int fft_snr_for_freq_locked(uint32_t freq_hz, bool fast)
{
    if (g_fft_count < 16u || g_fft_center_hz == 0 || g_fft_span_hz == 0 || freq_hz == 0 || g_fft_last_ms == 0) {
        return -1;
    }
    if ((now_ms() - g_fft_last_ms) > FFT_STALE_MS) {
        return -1;
    }
    double start_hz = (double)g_fft_center_hz - 0.5 * (double)g_fft_span_hz;
    double end_hz = (double)g_fft_center_hz + 0.5 * (double)g_fft_span_hz;
    if ((double)freq_hz < start_hz || (double)freq_hz > end_hz) {
        return -1;
    }
    double bin_hz = (double)g_fft_span_hz / (double)g_fft_count;
    double pos = ((double)freq_hz - start_hz) / bin_hz;
    double half_bins = 1500.0 / bin_hz;
    int b0 = (int)ceil(pos - 0.5 - half_bins);
    int b1 = (int)floor(pos - 0.5 + half_bins);
    if (b0 > b1) {
        b0 = b1 = (int)floor(pos);
    }
    if (b0 < 0) b0 = 0;
    if (b1 < 0) b1 = 0;
    if (b0 >= (int)g_fft_count) b0 = (int)g_fft_count - 1;
    if (b1 >= (int)g_fft_count) b1 = (int)g_fft_count - 1;
    const int16_t *snr_arr = fast ? g_fft_snr_fast : g_fft_snr_disp;
    int best = -1;
    for (int b = b0; b <= b1; b++) {
        int s = (int)snr_arr[b];
        if (s > best) best = s;
    }
    return best;
}

static void process_fft_block(const uint8_t *body, uint32_t body_size)
{
    uint32_t n = body_size;
    if (n > FFT_MAX_BINS) n = FFT_MAX_BINS;
    if (n < 16u) {
        return;
    }
    if (now_ms() < g_fft_holdoff_until_ms.load(std::memory_order_acquire)) {
        return;
    }

    pthread_mutex_lock(&g_state_mutex);
    uint32_t fft_center = 0;
    if (g_sync.canControl != 0) {
        fft_center = g_fft_anchor_mode ? g_anchor_center_freq : g_tracked_dev_center;
        if (fft_center == 0) {
            fft_center = (g_sync.fftCenter > 0) ? g_sync.fftCenter : g_sync.devCenter;
        }
    } else {
        fft_center = (g_sync.fftCenter > 0) ? g_sync.fftCenter : g_tracked_dev_center;
    }
    uint32_t fft_span = (g_dev.maxBandwidth > 0) ? g_dev.maxBandwidth : g_dev.maxSampleRate;
    uint32_t cur_freq = g_last_req_freq;
    pthread_mutex_unlock(&g_state_mutex);

    if (fft_center == 0 || fft_span == 0) {
        return;
    }

    // Suppress an isolated single-bin DC spike at center frequency (n/2 or n/2-1)
    uint32_t dc_idx = UINT32_MAX;
    float dc_val = 0.0f;
    if (n >= 2048u) {
        const uint32_t cands[2] = { n / 2u, (n / 2u) - 1u };
        for (int k = 0; k < 2; k++) {
            uint32_t c = cands[k];
            if (c > 0u && (c + 1u) < n) {
                float v = (float)body[c];
                float left = (float)body[c - 1u];
                float right = (float)body[c + 1u];
                float nbr_max = (left > right) ? left : right;
                if (v > nbr_max + 16.0f) {
                    dc_idx = c;
                    dc_val = 0.5f * (left + right);
                    break;
                }
            }
        }
    }

    uint32_t num_segs = fft_span / 500000u;
    if (num_segs < 1u) num_segs = 1u;
    if (num_segs > FFT_MAX_SEGS) num_segs = FFT_MAX_SEGS;
    uint32_t max_segs_for_n = n / 64u;
    if (max_segs_for_n < 1u) max_segs_for_n = 1u;
    if (num_segs > max_segs_for_n) num_segs = max_segs_for_n;

    pthread_mutex_lock(&g_fft_mutex);
    if (now_ms() < g_fft_holdoff_until_ms.load(std::memory_order_acquire)) {
        pthread_mutex_unlock(&g_fft_mutex);
        return;
    }
    bool reset_hold = (g_fft_count != n ||
                       g_fft_num_segs != num_segs ||
                       g_fft_center_hz != fft_center ||
                       g_fft_span_hz != fft_span ||
                       g_fft_last_ms == 0);
    if (reset_hold) {
        for (uint32_t i = 0; i < n; i++) {
            float raw = (i == dc_idx) ? dc_val : (float)body[i];
            g_fft_bins[i] = raw;
            g_fft_fast[i] = raw;
            g_fft_snr_disp[i] = -1;
            g_fft_snr_fast[i] = -1;
        }
    } else {
        for (uint32_t i = 0; i < n; i++) {
            float raw = (i == dc_idx) ? dc_val : (float)body[i];
            float cur = g_fft_bins[i];
            float delta = raw - cur;
            float alpha = (delta > 6.0f) ? 0.60f : ((delta < -6.0f) ? 0.35f : ((delta > 0.0f) ? 0.25f : 0.20f));
            g_fft_bins[i] = cur + alpha * delta;

            float fcur = g_fft_fast[i];
            float fdelta = raw - fcur;
            float falpha = (fdelta >= 0.0f) ? 0.80f : 0.55f;
            g_fft_fast[i] = fcur + falpha * fdelta;
        }
    }

    // Per-segment local 30th-percentile noise floor from smoothed bins (~500 kHz segments)
    float seg_center[FFT_MAX_SEGS];
    for (uint32_t s = 0; s < num_segs; s++) {
        uint32_t s_start = (uint32_t)(((uint64_t)s * n) / num_segs);
        uint32_t s_end = (uint32_t)(((uint64_t)(s + 1u) * n) / num_segs);
        if (s_end <= s_start) s_end = s_start + 1u;
        if (s_end > n) s_end = n;
        uint32_t hist[256] = {};
        for (uint32_t i = s_start; i < s_end; i++) {
            int bv = (int)lroundf(g_fft_bins[i]);
            if (bv < 0) bv = 0;
            if (bv > 255) bv = 255;
            hist[bv]++;
        }
        uint32_t seg_len = s_end - s_start;
        uint32_t target = (seg_len * 3u + 9u) / 10u;
        if (target < 1u) target = 1u;
        uint32_t cum = 0;
        uint8_t p30 = 0;
        for (uint32_t v = 0; v < 256u; v++) {
            cum += hist[v];
            if (cum >= target) {
                p30 = (uint8_t)v;
                break;
            }
        }
        float raw_fl = (float)p30;
        if (reset_hold) {
            g_fft_seg_floor[s] = raw_fl;
        } else {
            float fa = (raw_fl > g_fft_seg_floor[s]) ? 0.03f : 0.12f;
            g_fft_seg_floor[s] += fa * (raw_fl - g_fft_seg_floor[s]);
        }
        seg_center[s] = 0.5f * (float)(s_start + s_end - 1u);
    }

    // Piecewise-linear interpolation of segment floors (flat past outer centers)
    uint32_t seg_idx = 0;
    for (uint32_t i = 0; i < n; i++) {
        float fi = (float)i;
        if (num_segs == 1u || fi <= seg_center[0]) {
            g_fft_local_floor[i] = g_fft_seg_floor[0];
        } else if (fi >= seg_center[num_segs - 1u]) {
            g_fft_local_floor[i] = g_fft_seg_floor[num_segs - 1u];
        } else {
            while (seg_idx + 2u < num_segs && fi > seg_center[seg_idx + 1u]) {
                seg_idx++;
            }
            float x0 = seg_center[seg_idx];
            float x1 = seg_center[seg_idx + 1u];
            float t = (x1 > x0) ? ((fi - x0) / (x1 - x0)) : 0.0f;
            g_fft_local_floor[i] = g_fft_seg_floor[seg_idx] + t * (g_fft_seg_floor[seg_idx + 1u] - g_fft_seg_floor[seg_idx]);
        }
    }

    const float db_scale = (float)FFT_DB_RANGE / 255.0f;
    for (uint32_t i = 0; i < n; i++) {
        float floor_i = g_fft_local_floor[i];

        float diff = g_fft_bins[i] - floor_i;
        if (diff < 0.0f) diff = 0.0f;
        float snr_f = diff * db_scale;
        if (snr_f > (float)FFT_DB_RANGE) snr_f = (float)FFT_DB_RANGE;
        int prev = (int)g_fft_snr_disp[i];
        if (prev < 0) {
            g_fft_snr_disp[i] = (int16_t)lroundf(snr_f);
        } else if (prev > 0 && snr_f < 0.25f) {
            g_fft_snr_disp[i] = 0;
        } else if (fabsf(snr_f - (float)prev) >= 1.25f) {
            g_fft_snr_disp[i] = (int16_t)lroundf(snr_f);
        }

        float fdiff = g_fft_fast[i] - floor_i;
        if (fdiff < 0.0f) fdiff = 0.0f;
        float fsnr = fdiff * db_scale;
        if (fsnr > (float)FFT_DB_RANGE) fsnr = (float)FFT_DB_RANGE;
        g_fft_snr_fast[i] = (int16_t)lroundf(fsnr);
    }
    g_fft_count = n;
    g_fft_num_segs = num_segs;
    g_fft_center_hz = fft_center;
    g_fft_span_hz = fft_span;
    g_fft_last_ms = now_ms();
    int cur_snr = -1;
    int cur_fast_snr = -1;
    if (g_oor_muted.load(std::memory_order_acquire) == 0) {
        cur_snr = fft_snr_for_freq_locked(cur_freq, false);
        cur_fast_snr = fft_snr_for_freq_locked(cur_freq, true);
    }
    g_cur_snr_db.store(cur_snr, std::memory_order_relaxed);
    g_cur_fast_snr_db.store(cur_fast_snr, std::memory_order_relaxed);
    g_fft_retune_ms.store(0, std::memory_order_release);
    pthread_mutex_unlock(&g_fft_mutex);
}

static void process_iq_block(const uint8_t *body, uint32_t body_size, uint32_t msg_type, uint32_t hdr_gain_db)
{
    if (g_reset_dsp.exchange(0, std::memory_order_acq_rel)) {
        reset_dsp_state();
    }

    size_t bpiq = 0;
    switch (msg_type) {
        case MSG_UINT8_IQ: bpiq = 2; break;
        case MSG_INT16_IQ: bpiq = 4; break;
        case MSG_INT24_IQ: bpiq = 6; break;
        case MSG_FLOAT_IQ: bpiq = 8; break;
        default: return;
    }
    size_t count = body_size / bpiq;
    if (count == 0) {
        return;
    }

    if (g_oor_muted.load(std::memory_order_acquire)) {
        g_prev_rms = 0;
        g_rms.store(0, std::memory_order_relaxed);
        g_reset_dsp.store(1, std::memory_order_release);
        size_t out_total = 0;
        for (size_t s = 0; s < count; s++) {
            while (g_resamp_phase < 1.0) {
                out_total++;
                g_resamp_phase += g_resamp_step;
            }
            g_resamp_phase -= 1.0;
        }
        while (out_total > 0) {
            size_t chunk = (out_total > 4096u) ? 4096u : out_total;
            pthread_mutex_lock(&g_ring_mutex);
            for (size_t k = 0; k < chunk; k++) {
                ring_push_sample(0);
            }
            pthread_cond_signal(&g_ring_cond);
            pthread_mutex_unlock(&g_ring_mutex);
            out_total -= chunk;
        }
        return;
    }

    const float ref_dev = fmaxf(6000.0f, 0.5f * (float)g_bw_hz);
    const float fm_scale = (float)(g_fs_iq / (2.0 * M_PI)) * (16384.0f / ref_dev);
    bool afc_en = (g_afc_enabled.load(std::memory_order_relaxed) != 0);
    bool afc_cache_en = (g_afc_cache_enabled.load(std::memory_order_relaxed) != 0);
    if (g_afc_reset.exchange(0, std::memory_order_acq_rel) || !afc_en) {
        g_afc_hz = 0.0;
        g_afc_phase = 0.0;
        g_afc_cr_sum = 0.0;
        g_afc_cj_sum = 0.0;
        g_afc_p_sum = 0.0;
        g_afc_p2_sum = 0.0;
        g_afc_n = 0;
        g_afc_has_lock = false;
        g_afc_stage = 0;
        g_afc_settle_cnt = 0;
        g_afc_active_freq = afc_en ? g_afc_target_freq.load(std::memory_order_acquire) : 0u;
        g_afc_holdoff = (afc_en && g_afc_active_freq > 0) ? (size_t)(g_fs_iq * 0.10) : 0u;
        afc_cache_clear();
        g_afc_hz_disp.store(0, std::memory_order_relaxed);
    } else {
        uint32_t target = g_afc_target_freq.load(std::memory_order_acquire);
        if (target != g_afc_active_freq) {
            if (afc_cache_en && g_afc_active_freq > 0 && g_afc_has_lock) {
                afc_cache_save(g_afc_active_freq, g_afc_hz);
            }
            uint32_t prev_freq = g_afc_active_freq;
            g_afc_active_freq = target;
            double saved_hz = 0.0;
            if (afc_cache_en && afc_cache_lookup(target, &saved_hz)) {
                double max_afc = fmin(3000.0, 0.45 * (double)g_bw_hz);
                if (max_afc < 1000.0) max_afc = 1000.0;
                if (saved_hz > max_afc) saved_hz = max_afc;
                if (saved_hz < -max_afc) saved_hz = -max_afc;
                g_afc_hz = saved_hz;
                g_afc_has_lock = true;
                g_afc_stage = 1;
                g_afc_settle_cnt = 0;
            } else {
                g_afc_hz = 0.0;
                g_afc_has_lock = false;
                g_afc_stage = 0;
                g_afc_settle_cnt = 0;
            }
            g_afc_phase = 0.0;
            g_afc_cr_sum = 0.0;
            g_afc_cj_sum = 0.0;
            g_afc_p_sum = 0.0;
            g_afc_p2_sum = 0.0;
            g_afc_n = 0;
            g_afc_holdoff = (prev_freq > 0 && target > 0) ? (size_t)(g_fs_iq * 0.10) : 0u;
            g_afc_hz_disp.store((int)lround(g_afc_hz), std::memory_order_relaxed);
        }
    }

    bool afc_mix = (afc_en && (g_afc_hz != 0.0 || g_afc_phase != 0.0));
    double nco_r = cos(g_afc_phase);
    double nco_j = sin(g_afc_phase);
    double dphi = (2.0 * M_PI * g_afc_hz) / g_fs_iq;
    double step_r = cos(dphi);
    double step_j = sin(dphi);

    double pwr_sum = 0.0;
    int16_t out_batch[4096];
    size_t out_n = 0;

    for (size_t s = 0; s < count; s++) {
        const uint8_t *p = body + s * bpiq;
        float raw_i = 0.0f;
        float raw_q = 0.0f;

        if (msg_type == MSG_INT16_IQ) {
            int16_t iv = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
            int16_t qv = (int16_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8));
            raw_i = (float)iv / 32768.0f;
            raw_q = (float)qv / 32768.0f;
        } else if (msg_type == MSG_UINT8_IQ) {
            raw_i = ((float)p[0] - 127.5f) / 127.5f;
            raw_q = ((float)p[1] - 127.5f) / 127.5f;
            float ai = fabsf(raw_i);
            float aq = fabsf(raw_q);
            float mx = (ai > aq) ? ai : aq;
            if (mx > g_agc_peak) {
                g_agc_peak = mx;
            }
            g_agc_samples++;
        } else if (msg_type == MSG_INT24_IQ) {
            raw_i = (float)read_i24_le(p + 0) / 8388608.0f;
            raw_q = (float)read_i24_le(p + 3) / 8388608.0f;
        } else {
            raw_i = read_f32_le(p + 0);
            raw_q = read_f32_le(p + 4);
        }

        if (afc_mix) {
            float mi = (float)((double)raw_i * nco_r + (double)raw_q * nco_j);
            float mq = (float)((double)raw_q * nco_r - (double)raw_i * nco_j);
            raw_i = mi;
            raw_q = mq;
            double nr = nco_r * step_r - nco_j * step_j;
            double nj = nco_r * step_j + nco_j * step_r;
            nco_r = nr;
            nco_j = nj;
            if ((s & 1023u) == 1023u) {
                double inv = 1.0 / sqrt(nco_r * nco_r + nco_j * nco_j);
                nco_r *= inv;
                nco_j *= inv;
            }
        }

        // Complex channel LPF (symmetric odd FIR)
        g_iq_hist_i[g_iq_hist_idx] = raw_i;
        g_iq_hist_q[g_iq_hist_idx] = raw_q;

        float acc_i = 0.0f;
        float acc_q = 0.0f;
        int idx_a = g_iq_hist_idx;
        int idx_b = g_iq_hist_idx + 1;
        if (idx_b >= IQ_FIR_TAPS) idx_b = 0;

        constexpr int HALF = (IQ_FIR_TAPS - 1) / 2;
        for (int k = 0; k < HALF; k++) {
            float tap = g_iq_fir_taps[k];
            acc_i += tap * (g_iq_hist_i[idx_a] + g_iq_hist_i[idx_b]);
            acc_q += tap * (g_iq_hist_q[idx_a] + g_iq_hist_q[idx_b]);
            idx_a--;
            if (idx_a < 0) idx_a = IQ_FIR_TAPS - 1;
            idx_b++;
            if (idx_b >= IQ_FIR_TAPS) idx_b = 0;
        }
        float ctap = g_iq_fir_taps[HALF];
        acc_i += ctap * g_iq_hist_i[idx_a];
        acc_q += ctap * g_iq_hist_q[idx_a];

        g_iq_hist_idx++;
        if (g_iq_hist_idx >= IQ_FIR_TAPS) g_iq_hist_idx = 0;

        double p_inst = (double)acc_i * (double)acc_i + (double)acc_q * (double)acc_q;
        pwr_sum += p_inst;

        // FM discriminator (rate-independent)
        bool prev_nz = (g_fm_prev_i != 0.0f || g_fm_prev_q != 0.0f);
        float cr = acc_i * g_fm_prev_i + acc_q * g_fm_prev_q;
        float cj = acc_q * g_fm_prev_i - acc_i * g_fm_prev_q;
        g_fm_prev_i = acc_i;
        g_fm_prev_q = acc_q;
        if (afc_en) {
            if (g_afc_holdoff > 0) {
                g_afc_holdoff--;
            } else if (prev_nz) {
                g_afc_cr_sum += (double)cr;
                g_afc_cj_sum += (double)cj;
                g_afc_p_sum += p_inst;
                g_afc_p2_sum += p_inst * p_inst;
                g_afc_n++;
            }
        }
        float dtheta = (cr == 0.0f && cj == 0.0f) ? 0.0f : atan2f(cj, cr);
        float fm = dtheta * fm_scale;

        // Audio anti-alias LPF (symmetric odd FIR)
        g_aud_hist[g_aud_hist_idx] = fm;
        float aud = 0.0f;
        int aa = g_aud_hist_idx;
        int ab = g_aud_hist_idx + 1;
        if (ab >= AUD_FIR_TAPS) ab = 0;
        constexpr int AHALF = (AUD_FIR_TAPS - 1) / 2;
        for (int k = 0; k < AHALF; k++) {
            aud += g_aud_fir_taps[k] * (g_aud_hist[aa] + g_aud_hist[ab]);
            aa--;
            if (aa < 0) aa = AUD_FIR_TAPS - 1;
            ab++;
            if (ab >= AUD_FIR_TAPS) ab = 0;
        }
        aud += g_aud_fir_taps[AHALF] * g_aud_hist[aa];
        g_aud_hist_idx++;
        if (g_aud_hist_idx >= AUD_FIR_TAPS) g_aud_hist_idx = 0;

        // 4-point Catmull-Rom resampler: fs_iq -> 48000 Hz
        g_resamp_y[0] = g_resamp_y[1];
        g_resamp_y[1] = g_resamp_y[2];
        g_resamp_y[2] = g_resamp_y[3];
        g_resamp_y[3] = aud;

        while (g_resamp_phase < 1.0) {
            float v = catmull_rom(g_resamp_y[0], g_resamp_y[1], g_resamp_y[2], g_resamp_y[3], (float)g_resamp_phase);
            if (v > 32767.0f) v = 32767.0f;
            if (v < -32767.0f) v = -32767.0f;
            out_batch[out_n++] = (int16_t)v;
            if (out_n == 4096u) {
                pthread_mutex_lock(&g_ring_mutex);
                for (size_t k = 0; k < out_n; k++) {
                    ring_push_sample(out_batch[k]);
                }
                pthread_cond_signal(&g_ring_cond);
                pthread_mutex_unlock(&g_ring_mutex);
                out_n = 0;
            }
            g_resamp_phase += g_resamp_step;
        }
        g_resamp_phase -= 1.0;
    }

    if (afc_mix) {
        g_afc_phase = atan2(nco_j, nco_r);
    }

    size_t req_window = (g_afc_stage == 0) ? g_afc_window : g_afc_track_window;
    if (afc_en && g_afc_n >= req_window) {
        double inv_n = 1.0 / (double)g_afc_n;
        double mean_p = g_afc_p_sum * inv_n;
        double mean_p2 = g_afc_p2_sum * inv_n;
        double flatness = (mean_p2 > 0.0) ? ((mean_p * mean_p) / mean_p2) : 0.0;
        if (mean_p > 1e-10 && flatness > 0.70 &&
            (g_afc_cr_sum != 0.0 || g_afc_cj_sum != 0.0)) {
            double err_hz = atan2(g_afc_cj_sum, g_afc_cr_sum) * (g_fs_iq / (2.0 * M_PI));
            if (fabs(err_hz) <= 3500.0) {
                double max_afc = fmin(3000.0, 0.45 * (double)g_bw_hz);
                if (max_afc < 1000.0) max_afc = 1000.0;
                double step = 0.0;
                bool apply_step = false;
                if (g_afc_stage == 0) {
                    step = 0.25 * err_hz;
                    if (step > 400.0) step = 400.0;
                    if (step < -400.0) step = -400.0;
                    apply_step = true;
                    if (fabs(err_hz) < 120.0) {
                        g_afc_settle_cnt++;
                        if (g_afc_settle_cnt >= 2) {
                            g_afc_stage = 1;
                            g_afc_settle_cnt = 0;
                        }
                    } else {
                        g_afc_settle_cnt = 0;
                    }
                } else if (g_afc_stage == 1) {
                    if (fabs(err_hz) > 350.0) {
                        g_afc_stage = 0;
                        g_afc_settle_cnt = 0;
                        g_afc_has_lock = false;
                        step = 0.25 * err_hz;
                        if (step > 400.0) step = 400.0;
                        if (step < -400.0) step = -400.0;
                        apply_step = true;
                    } else if (fabs(err_hz) < 15.0) {
                        g_afc_stage = 2;
                        g_afc_settle_cnt = 0;
                    } else {
                        step = 0.50 * err_hz;
                        if (step > 150.0) step = 150.0;
                        if (step < -150.0) step = -150.0;
                        apply_step = true;
                        g_afc_settle_cnt++;
                        if (g_afc_settle_cnt >= 4 && fabs(err_hz) < 35.0) {
                            g_afc_stage = 2;
                            g_afc_settle_cnt = 0;
                        }
                    }
                } else {
                    if (fabs(err_hz) > 350.0) {
                        g_afc_stage = 0;
                        g_afc_settle_cnt = 0;
                        g_afc_has_lock = false;
                        step = 0.25 * err_hz;
                        if (step > 400.0) step = 400.0;
                        if (step < -400.0) step = -400.0;
                        apply_step = true;
                    } else if (fabs(err_hz) >= 35.0) {
                        step = 0.10 * err_hz;
                        if (step > 80.0) step = 80.0;
                        if (step < -80.0) step = -80.0;
                        apply_step = true;
                    }
                }
                if (apply_step) {
                    g_afc_hz += step;
                    if (g_afc_hz > max_afc) g_afc_hz = max_afc;
                    if (g_afc_hz < -max_afc) g_afc_hz = -max_afc;
                    if (g_afc_stage >= 1) {
                        g_afc_has_lock = true;
                        if (afc_cache_en && g_afc_active_freq > 0) {
                            afc_cache_save(g_afc_active_freq, g_afc_hz);
                        }
                    }
                    g_afc_hz_disp.store((int)lround(g_afc_hz), std::memory_order_relaxed);
                }
            }
        }
        g_afc_cr_sum = 0.0;
        g_afc_cj_sum = 0.0;
        g_afc_p_sum = 0.0;
        g_afc_p2_sum = 0.0;
        g_afc_n = 0;
    }

    if (out_n > 0) {
        pthread_mutex_lock(&g_ring_mutex);
        for (size_t k = 0; k < out_n; k++) {
            ring_push_sample(out_batch[k]);
        }
        pthread_cond_signal(&g_ring_cond);
        pthread_mutex_unlock(&g_ring_mutex);
    }

    // Channel RMS meter compensated for SpyServer digital gain
    double mean_pwr = pwr_sum / (double)count;
    double raw_rms = sqrt(0.5 * mean_pwr) * 32768.0;
    if (hdr_gain_db > 0) {
        raw_rms *= pow(10.0, -(double)hdr_gain_db / 20.0);
    }
    long int cur_rms = (long int)raw_rms;
    if (cur_rms < 0) cur_rms = 0;
    g_prev_rms = (g_prev_rms * 3 + cur_rms) / 4;
    g_rms.store(g_prev_rms, std::memory_order_relaxed);

    // Auto iqDigitalGain for uint8 streams (keeps peak near -12 dBFS)
    if (g_iq_fmt == FMT_UINT8 && g_agc_samples >= g_agc_window) {
        float peak = g_agc_peak;
        g_agc_samples = 0;
        g_agc_peak = 0.0f;
        float peak_db = (peak > 1e-4f) ? (20.0f * log10f(peak)) : -80.0f;
        if (peak_db < -20.0f || peak_db > -3.0f) {
            int delta = (int)lroundf(-12.0f - peak_db);
            if (delta < -6) delta = -6;
            if (delta > 12) delta = 12;
            int new_gain = g_digital_gain_db + delta;
            if (new_gain < 0) new_gain = 0;
            if (new_gain > 60) new_gain = 60;
            if (new_gain != g_digital_gain_db) {
                g_digital_gain_db = new_gain;
                send_set_setting(SETTING_IQ_DIGITAL_GAIN, (uint32_t)new_gain);
            }
        }
    }
}

static int connect_and_handshake(bool is_retry, const char **err_out)
{
    const char *conn_err = "Connection failed or timed out";
    int sock = connect_tcp(g_cfg_host, g_cfg_port, is_retry, &conn_err);
    if (sock < 0) {
        if (err_out) *err_out = conn_err;
        return -1;
    }

    if (send_hello_fd(sock, "DSD-FME") < 0) {
        if (!is_retry) {
            fprintf(stderr, "SpyServer: failed to send HELLO.\n");
        }
        close(sock);
        if (err_out) *err_out = "Failed to send HELLO";
        return -1;
    }

    bool got_dev = false;
    bool got_sync = false;
    uint8_t hdr[SPYSERVER_HDR_SIZE];
    std::vector<uint8_t> body;
    int64_t deadline = now_ms() + SPYSERVER_TIMEOUT_MS;

    while (!got_dev || !got_sync) {
        int rc = recv_all(sock, hdr, sizeof(hdr), deadline);
        if (rc < 0) {
            const char *msg = (rc == -2)
                                  ? "Server busy (max clients reached) or rejected"
                                  : ((rc == -1) ? "Handshake timed out" : "Handshake failed");
            if (!is_retry) {
                fprintf(stderr, "SpyServer: %s.\n", msg);
            }
            close(sock);
            if (err_out) *err_out = msg;
            return -1;
        }
        uint32_t msg_type = read_u32_le(hdr + 4) & 0xFFFFu;
        uint32_t body_size = read_u32_le(hdr + 16);
        if (body_size > SPYSERVER_MAX_BODY_SIZE) {
            if (!is_retry) {
                fprintf(stderr, "SpyServer: invalid handshake frame size %u.\n", body_size);
            }
            close(sock);
            if (err_out) *err_out = "Invalid handshake frame size";
            return -1;
        }
        if (body_size > body.size()) {
            body.resize(body_size);
        }
        if (body_size > 0) {
            int brc = recv_all(sock, body.data(), body_size, deadline);
            if (brc < 0) {
                const char *msg = (brc == -2)
                                      ? "Server busy (max clients reached) or rejected"
                                      : ((brc == -1) ? "Handshake timed out" : "Handshake body read failed");
                if (!is_retry) {
                    fprintf(stderr, "SpyServer: %s.\n", msg);
                }
                close(sock);
                if (err_out) *err_out = msg;
                return -1;
            }
        }
        if (msg_type == MSG_DEVICE_INFO && body_size >= 48u) {
            parse_device_info(body.data());
            got_dev = true;
        } else if (msg_type == MSG_CLIENT_SYNC && body_size >= 36u) {
            parse_client_sync(body.data(), false);
            got_sync = true;
        }
    }

    pthread_mutex_lock(&g_state_mutex);
    DeviceInfo dev = g_dev;
    ClientSync sync = g_sync;
    uint32_t csv_center = g_csv_center_cfg;
    uint32_t csv_span = g_csv_span_cfg;
    uint32_t last_req = g_last_req_freq;
    int bw_hz = g_bw_hz;
    pthread_mutex_unlock(&g_state_mutex);

    if (dev.maxSampleRate == 0) {
        if (!is_retry) {
            fprintf(stderr, "SpyServer: invalid DeviceInfo (maxSampleRate=0).\n");
        }
        close(sock);
        if (err_out) *err_out = "Invalid DeviceInfo (maxSampleRate=0)";
        return -1;
    }

    double min_desired_fs = fmax(48000.0, (double)bw_hz * 2.5);
    uint32_t min_stage = (dev.minIqDecim > 24u) ? 24u : dev.minIqDecim;
    uint32_t max_stage = (dev.decimStages > 0) ? (dev.decimStages - 1u) : min_stage;
    if (max_stage > 24u) max_stage = 24u;
    if (max_stage < min_stage) max_stage = min_stage;

    uint32_t chosen_stage = min_stage;
    for (uint32_t st = max_stage; st >= min_stage; st--) {
        double fs = (double)dev.maxSampleRate / (double)(1u << st);
        if (fs >= min_desired_fs) {
            chosen_stage = st;
            break;
        }
        if (st == min_stage) break;
    }
    uint32_t iq_decim = chosen_stage;
    double fs_iq = (double)dev.maxSampleRate / (double)(1u << chosen_stage);
    uint32_t iq_fmt = (dev.forcedIqFormat != 0) ? dev.forcedIqFormat : FMT_INT16;
    int digital_gain_db = (iq_fmt == FMT_UINT8) ? 20 : 0;

    pthread_mutex_lock(&g_state_mutex);
    g_iq_decim = iq_decim;
    g_fs_iq = fs_iq;
    g_iq_fmt = iq_fmt;
    g_digital_gain_db = digital_gain_db;
    pthread_mutex_unlock(&g_state_mutex);

    bool freq_was_zero = (last_req == 0);
    if (freq_was_zero) {
        last_req = (sync.iqCenter > 0) ? sync.iqCenter : sync.devCenter;
    } else if (!sync.canControl &&
               sync.minIqCenter > 0 &&
               sync.maxIqCenter > sync.minIqCenter &&
               (last_req < sync.minIqCenter || last_req > sync.maxIqCenter)) {
        fprintf(stderr,
                "SpyServer: WARNING - read-only server, %.6f MHz is outside allowed IQ window %.6f..%.6f MHz.\n",
                (double)last_req / 1e6,
                (double)sync.minIqCenter / 1e6,
                (double)sync.maxIqCenter / 1e6);
        g_warned_ro_tune.store(1, std::memory_order_relaxed);
    }

    bool send_ok = true;
    int cur_gain = (int)sync.gain;
    if (!g_init_gain_applied && g_cfg_init_gain >= 0) {
        int want = g_cfg_init_gain;
        if (want > (int)dev.maxGainIdx) want = (int)dev.maxGainIdx;
        if (sync.canControl) {
            send_ok = send_ok && (send_set_setting_fd(sock, SETTING_GAIN, (uint32_t)want) == 0);
            if (send_ok) {
                pthread_mutex_lock(&g_state_mutex);
                g_sync.gain = (uint32_t)want;
                pthread_mutex_unlock(&g_state_mutex);
                cur_gain = want;
            }
        } else if (!is_retry) {
            fprintf(stderr, "SpyServer: read-only access (canControl=no); keeping server gain %d.\n", cur_gain);
        }
    }

    init_dsp(fs_iq, bw_hz);
    clear_fft_state();

    uint32_t half_bw = dev.maxBandwidth / 2u;
    if (half_bw > 50000u) {
        half_bw -= 50000u;
    }
    bool use_csv_center = false;
    if (sync.canControl != 0) {
        uint32_t cluster_center = 0u;
        int cluster_count = 0;
        pthread_mutex_lock(&g_state_mutex);
        bool has_cluster = compute_cluster_center_locked(freq_was_zero ? 0u : last_req,
                                                         dev.maxBandwidth,
                                                         &cluster_center, &cluster_count);
        bool csv_list_empty = g_csv_freqs.empty();
        pthread_mutex_unlock(&g_state_mutex);
        if (has_cluster) {
            use_csv_center = true;
            csv_center = cluster_center;
        } else if (csv_list_empty) {
            use_csv_center = (csv_center > 0 &&
                              csv_span > 0 &&
                              csv_span < dev.maxBandwidth &&
                              csv_span + 100000u <= dev.maxBandwidth);
            if (use_csv_center && !freq_was_zero && last_req > 0) {
                uint32_t diff = (last_req > csv_center) ? (last_req - csv_center) : (csv_center - last_req);
                if (diff > half_bw) {
                    use_csv_center = false;
                }
            }
        }
    }

    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_STREAMING_MODE, STREAM_MODE_FFT_IQ) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_FORMAT, FMT_UINT8) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_DISPLAY_PIXELS, FFT_DISPLAY_PIXELS) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_DECIMATION, 0u) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_DB_OFFSET, 0u) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_DB_RANGE, FFT_DB_RANGE) == 0);

    if (use_csv_center) {
        if (freq_was_zero) {
            last_req = csv_center;
        }
        pthread_mutex_lock(&g_state_mutex);
        g_fft_stream_active = 1;
        g_fft_anchor_mode = 1;
        g_anchor_center_freq = csv_center;
        g_tracked_dev_center = csv_center;
        if (g_last_req_freq == 0) {
            g_last_req_freq = last_req;
        }
        update_oor_muted_locked();
        pthread_mutex_unlock(&g_state_mutex);
        send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_FREQUENCY, csv_center) == 0);
    } else {
        pthread_mutex_lock(&g_state_mutex);
        g_fft_stream_active = 1;
        g_fft_anchor_mode = 0;
        g_anchor_center_freq = 0;
        if (sync.canControl && last_req > 0) {
            g_tracked_dev_center = last_req;
        } else {
            g_tracked_dev_center = sync.devCenter;
        }
        if (g_last_req_freq == 0 && last_req > 0) {
            g_last_req_freq = last_req;
        }
        update_oor_muted_locked();
        pthread_mutex_unlock(&g_state_mutex);
        if (sync.canControl && last_req > 0) {
            send_ok = send_ok && (send_set_setting_fd(sock, SETTING_FFT_FREQUENCY, last_req) == 0);
        }
    }

    uint32_t sent_iq_freq = (last_req > 0) ? last_req : (use_csv_center ? csv_center : 0u);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_IQ_FORMAT, iq_fmt) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_IQ_DECIMATION, iq_decim) == 0);
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_IQ_DIGITAL_GAIN, (uint32_t)digital_gain_db) == 0);
    if (sent_iq_freq > 0) {
        send_ok = send_ok && (send_set_setting_fd(sock, SETTING_IQ_FREQUENCY, sent_iq_freq) == 0);
    }
    send_ok = send_ok && (send_set_setting_fd(sock, SETTING_STREAMING_ENABLED, 1u) == 0);

    if (!send_ok) {
        if (!is_retry) {
            fprintf(stderr, "SpyServer: connection closed during stream setup.\n");
        }
        close(sock);
        if (err_out) *err_out = "Connection closed during setup";
        return -1;
    }

    g_init_gain_applied = 1;
    spyserver_clean_queue();
    g_reconnect_sync_opts.store(1, std::memory_order_release);
    if (is_retry && sync.canControl != 0) {
        g_ambe_reprobe_at_ms.store(now_ms() + 500, std::memory_order_relaxed);
        g_ambe_reprobe_left.store(3, std::memory_order_release);
    }

    pthread_mutex_lock(&g_tx_mutex);
    if (g_stop.load(std::memory_order_relaxed) || exitflag) {
        pthread_mutex_unlock(&g_tx_mutex);
        close(sock);
        if (err_out) *err_out = "Interrupted";
        return -1;
    }
    g_sock.store(sock, std::memory_order_release);

    pthread_mutex_lock(&g_state_mutex);
    uint32_t cur_req = g_last_req_freq;
    update_oor_muted_locked();
    g_error_msg[0] = '\0';
    pthread_mutex_unlock(&g_state_mutex);
    g_has_error.store(0, std::memory_order_release);
    g_initial_connect.store(0, std::memory_order_release);
    g_retrying.store(0, std::memory_order_release);
    g_disconnected.store(0, std::memory_order_relaxed);
    g_rx_bytes_total.store(0, std::memory_order_relaxed);
    g_rx_rate_reset.store(1, std::memory_order_release);
    g_sync_req_us.store(0, std::memory_order_release);
    g_iq_drops.store(0, std::memory_order_relaxed);
    g_iq_seq_ignore_until_ms.store(0, std::memory_order_release);
    g_next_retry_ms.store(0, std::memory_order_relaxed);

    bool need_fft_holdoff = false;
    if (cur_req > 0 && cur_req != sent_iq_freq && !g_oor_muted.load(std::memory_order_acquire)) {
        bool send_fft = false;
        uint32_t fft_target = cur_req;
        if (sync.canControl) {
            uint32_t diff = (cur_req > csv_center)
                                ? (cur_req - csv_center)
                                : (csv_center - cur_req);
            if (!use_csv_center || diff > half_bw) {
                uint32_t new_center = cur_req;
                bool new_anchor = false;
                pthread_mutex_lock(&g_state_mutex);
                if (compute_cluster_center_locked(cur_req, dev.maxBandwidth, &new_center, NULL)) {
                    new_anchor = true;
                } else {
                    new_center = cur_req;
                }
                g_fft_anchor_mode = new_anchor ? 1 : 0;
                g_anchor_center_freq = new_anchor ? new_center : 0u;
                g_tracked_dev_center = new_center;
                pthread_mutex_unlock(&g_state_mutex);
                use_csv_center = new_anchor;
                csv_center = new_anchor ? new_center : 0u;
                fft_target = new_center;
                send_fft = true;
            }
        }
        if (send_fft) {
            send_set_setting_fd(sock, SETTING_FFT_FREQUENCY, fft_target);
            send_set_setting_fd(sock, SETTING_IQ_FREQUENCY, cur_req);
            need_fft_holdoff = true;
        } else {
            send_set_setting_fd(sock, SETTING_IQ_FREQUENCY, cur_req);
        }
    }
    g_afc_target_freq.store((cur_req > 0) ? cur_req : sent_iq_freq, std::memory_order_release);
    pthread_mutex_unlock(&g_tx_mutex);
    if (need_fft_holdoff) {
        begin_fft_retune_holdoff();
    }

    const char *prefix = is_retry ? "SpyServer (reconnected)" : "SpyServer";
    if (use_csv_center) {
        fprintf(stderr,
                "%s: %s:%d (%s, %.3f MSPS, canControl=%s, gain=%d/%u, fmt=%s, IQ=%.2f kS/s, BW=%d Hz, center=%.6f MHz)\n",
                prefix,
                g_cfg_host,
                g_cfg_port,
                device_type_name(dev.deviceType),
                (double)dev.maxSampleRate / 1e6,
                sync.canControl ? "yes" : "no",
                cur_gain,
                dev.maxGainIdx,
                iq_fmt_name(iq_fmt),
                fs_iq / 1e3,
                bw_hz,
                (double)csv_center / 1e6);
    } else {
        fprintf(stderr,
                "%s: %s:%d (%s, %.3f MSPS, canControl=%s, gain=%d/%u, fmt=%s, IQ=%.2f kS/s, BW=%d Hz)\n",
                prefix,
                g_cfg_host,
                g_cfg_port,
                device_type_name(dev.deviceType),
                (double)dev.maxSampleRate / 1e6,
                sync.canControl ? "yes" : "no",
                cur_gain,
                dev.maxGainIdx,
                iq_fmt_name(iq_fmt),
                fs_iq / 1e3,
                bw_hz);
    }
    return 0;
}

static void emit_err_silence(int16_t *sample)
{
    static int err_sample_cnt = 0;
    *sample = 0;
    if (++err_sample_cnt >= 960) {
        err_sample_cnt = 0;
        struct timespec ts = {0, 20000000L}; // 20 ms
        nanosleep(&ts, NULL);
    }
}

static void *rx_thread_fn(void *arg)
{
    UNUSED(arg);
    uint8_t hdr[SPYSERVER_HDR_SIZE];
    std::vector<uint8_t> body;

    while (!g_stop.load(std::memory_order_relaxed) && !exitflag) {
        if (g_sock.load(std::memory_order_acquire) < 0) {
            while (!g_stop.load(std::memory_order_relaxed) && !exitflag) {
                if (g_retry_now_req.exchange(0, std::memory_order_acq_rel)) {
                    break;
                }
                int64_t next_ms = g_next_retry_ms.load(std::memory_order_relaxed);
                if (next_ms == 0 || now_ms() >= next_ms) {
                    break;
                }
                struct timespec ts = {0, 50000000L}; // 50 ms
                nanosleep(&ts, NULL);
            }
            if (g_stop.load(std::memory_order_relaxed) || exitflag) {
                break;
            }
            g_retry_now_req.store(0, std::memory_order_relaxed);
            bool is_initial = (g_initial_connect.load(std::memory_order_acquire) != 0);
            g_retrying.store(1, std::memory_order_release);
            const char *err = "Connection failed or timed out";
            int rc = connect_and_handshake(!is_initial, &err);
            if (rc == 0) {
                g_initial_connect.store(0, std::memory_order_release);
                g_retrying.store(0, std::memory_order_release);
                pthread_mutex_lock(&g_ring_mutex);
                pthread_cond_broadcast(&g_ring_cond);
                pthread_mutex_unlock(&g_ring_mutex);
            } else if (!g_stop.load(std::memory_order_relaxed) && !exitflag) {
                set_spyserver_error(err);
                g_next_retry_ms.store(now_ms() + SPYSERVER_RETRY_MS, std::memory_order_relaxed);
                g_retrying.store(0, std::memory_order_release);
                g_initial_connect.store(0, std::memory_order_release);
                continue;
            } else {
                g_retrying.store(0, std::memory_order_release);
                g_initial_connect.store(0, std::memory_order_release);
                break;
            }
        }

        const char *disc_err = "Server closed the connection";
        bool iq_seq_valid = false;
        uint32_t iq_last_seq = 0;
        while (!g_stop.load(std::memory_order_relaxed) && !exitflag) {
            int sock = g_sock.load(std::memory_order_acquire);
            if (sock < 0) {
                break;
            }
            if (recv_all(sock, hdr, sizeof(hdr), -1) < 0) {
                break;
            }
            uint32_t msg_type_raw = read_u32_le(hdr + 4);
            uint32_t msg_type = msg_type_raw & 0xFFFFu;
            uint32_t hdr_gain_db = (msg_type_raw >> 16) & 0xFFFFu;
            uint32_t seq_num = read_u32_le(hdr + 12);
            uint32_t body_size = read_u32_le(hdr + 16);

            if (body_size > SPYSERVER_MAX_BODY_SIZE) {
                fprintf(stderr, "\nSpyServer: invalid frame size %u, disconnecting.\n", body_size);
                disc_err = "Invalid frame size, disconnected";
                break;
            }
            if (body_size > body.size()) {
                body.resize(body_size);
            }
            if (body_size > 0 && recv_all(sock, body.data(), body_size, -1) < 0) {
                break;
            }
            g_rx_bytes_total.fetch_add((uint64_t)(sizeof(hdr) + body_size), std::memory_order_relaxed);

            if (msg_type == MSG_DEVICE_INFO && body_size >= 48u) {
                parse_device_info(body.data());
            } else if (msg_type == MSG_CLIENT_SYNC && body_size >= 36u) {
                int64_t req_us = g_sync_req_us.exchange(0, std::memory_order_acq_rel);
                if (req_us > 0) {
                    int64_t dt_us = now_us() - req_us;
                    if (dt_us >= 0 && dt_us < 5000000LL) {
                        int sample_ms = (int)((dt_us + 500) / 1000);
                        if (sample_ms > 9999) sample_ms = 9999;
                        int prev_ms = g_latency_ms.load(std::memory_order_relaxed);
                        int next_ms = (prev_ms >= 0) ? ((prev_ms * 3 + sample_ms + 2) / 4) : sample_ms;
                        g_latency_ms.store(next_ms, std::memory_order_release);
                    }
                }
                bool was_oor_muted = (g_oor_muted.load(std::memory_order_acquire) != 0);
                parse_client_sync(body.data(), true);
                if (g_regained_ctrl.exchange(0, std::memory_order_acq_rel)) {
                    pthread_mutex_lock(&g_state_mutex);
                    uint32_t csv_center = g_csv_center_cfg;
                    uint32_t csv_span = g_csv_span_cfg;
                    uint32_t last_req = g_last_req_freq;
                    uint32_t max_bw = g_dev.maxBandwidth;
                    bool was_anchor = (g_fft_anchor_mode != 0);
                    bool fft_active = (g_fft_stream_active != 0);
                    uint32_t anchor_freq = g_anchor_center_freq;
                    uint32_t cur_iq_center = g_sync.iqCenter;
                    uint32_t cur_fft_center = (g_sync.fftCenter > 0) ? g_sync.fftCenter : g_sync.devCenter;
                    uint32_t cluster_center = 0u;
                    int cluster_count = 0;
                    bool has_cluster = compute_cluster_center_locked(last_req, max_bw,
                                                                     &cluster_center, &cluster_count);
                    bool csv_list_empty = g_csv_freqs.empty();
                    pthread_mutex_unlock(&g_state_mutex);

                    g_warned_ro_tune.store(0, std::memory_order_relaxed);
                    g_ambe_reprobe_at_ms.store(now_ms() + 500, std::memory_order_relaxed);
                    g_ambe_reprobe_left.store(3, std::memory_order_release);

                    bool need_retune = was_oor_muted || (last_req > 0 && cur_iq_center != last_req);
                    uint32_t half_bw = max_bw / 2u;
                    if (half_bw > 50000u) {
                        half_bw -= 50000u;
                    }
                    bool csv_valid = false;
                    if (has_cluster) {
                        csv_valid = true;
                        csv_center = cluster_center;
                    } else if (csv_list_empty) {
                        csv_valid = (csv_center > 0 && csv_span > 0 &&
                                     csv_span < max_bw && csv_span + 100000u <= max_bw);
                        if (csv_valid && last_req > 0) {
                            uint32_t diff = (last_req > csv_center)
                                                ? (last_req - csv_center)
                                                : (csv_center - last_req);
                            if (diff > half_bw) {
                                csv_valid = false;
                            }
                        }
                    }
                    bool need_anchor = (csv_valid && (!was_anchor || anchor_freq != csv_center || cur_fft_center != csv_center));

                    if (!need_retune && !need_anchor) {
                        if (was_anchor && csv_valid && anchor_freq > 0) {
                            pthread_mutex_lock(&g_state_mutex);
                            g_tracked_dev_center = anchor_freq;
                            pthread_mutex_unlock(&g_state_mutex);
                        } else if (was_anchor && !csv_valid) {
                            pthread_mutex_lock(&g_state_mutex);
                            g_fft_anchor_mode = 0;
                            g_anchor_center_freq = 0u;
                            pthread_mutex_unlock(&g_state_mutex);
                        }
                    } else {
                        uint32_t target_freq = (last_req > 0) ? last_req : csv_center;
                        if (was_oor_muted) {
                            g_afc_reset.store(1, std::memory_order_release);
                            g_afc_hz_disp.store(0, std::memory_order_relaxed);
                        }
                        if (need_anchor) {
                            begin_fft_retune_holdoff();
                            pthread_mutex_lock(&g_state_mutex);
                            g_fft_stream_active = 1;
                            g_fft_anchor_mode = 1;
                            g_anchor_center_freq = csv_center;
                            g_tracked_dev_center = csv_center;
                            pthread_mutex_unlock(&g_state_mutex);
                            if (fft_active) {
                                send_set_setting(SETTING_FFT_FREQUENCY, csv_center);
                                if (target_freq > 0) {
                                    send_set_setting(SETTING_IQ_FREQUENCY, target_freq);
                                }
                                begin_fft_retune_holdoff();
                            } else {
                                send_set_setting(SETTING_STREAMING_ENABLED, 0u);
                                send_set_setting(SETTING_STREAMING_MODE, STREAM_MODE_FFT_IQ);
                                send_set_setting(SETTING_FFT_FORMAT, FMT_UINT8);
                                send_set_setting(SETTING_FFT_DISPLAY_PIXELS, FFT_DISPLAY_PIXELS);
                                send_set_setting(SETTING_FFT_DECIMATION, 0u);
                                send_set_setting(SETTING_FFT_DB_OFFSET, 0u);
                                send_set_setting(SETTING_FFT_DB_RANGE, FFT_DB_RANGE);
                                send_set_setting(SETTING_FFT_FREQUENCY, csv_center);
                                if (target_freq > 0) {
                                    send_set_setting(SETTING_IQ_FREQUENCY, target_freq);
                                }
                                send_set_setting(SETTING_STREAMING_ENABLED, 1u);
                                g_iq_seq_ignore_until_ms.store(now_ms() + 1000, std::memory_order_release);
                                begin_fft_retune_holdoff();
                            }
                        } else {
                            uint32_t new_center = csv_valid ? csv_center : last_req;
                            bool do_fft = (new_center > 0 && (was_anchor || fft_active));
                            if (do_fft) {
                                begin_fft_retune_holdoff();
                            }
                            pthread_mutex_lock(&g_state_mutex);
                            if (!csv_valid) {
                                g_fft_anchor_mode = 0;
                                g_anchor_center_freq = 0u;
                            } else if (new_center > 0) {
                                g_fft_anchor_mode = 1;
                                g_anchor_center_freq = new_center;
                            }
                            if (new_center > 0) {
                                g_tracked_dev_center = new_center;
                            }
                            pthread_mutex_unlock(&g_state_mutex);
                            if (do_fft) {
                                send_set_setting(SETTING_FFT_FREQUENCY, new_center);
                            }
                            if (last_req > 0) {
                                send_set_setting(SETTING_IQ_FREQUENCY, last_req);
                            }
                            if (do_fft) {
                                begin_fft_retune_holdoff();
                            }
                        }
                        uint32_t tuned_freq = need_anchor ? target_freq : last_req;
                        if (tuned_freq > 0) {
                            g_afc_target_freq.store(tuned_freq, std::memory_order_release);
                        }
                        g_reset_dsp.store(1, std::memory_order_release);
                        spyserver_clean_queue();
                        fprintf(stderr,
                                "\nSpyServer: regained control - tuned to %.6f MHz\n",
                                (double)target_freq / 1e6);
                    }
                } else if (was_oor_muted && !g_oor_muted.load(std::memory_order_acquire)) {
                    pthread_mutex_lock(&g_state_mutex);
                    uint32_t last_req = g_last_req_freq;
                    uint32_t cur_iq_center = g_sync.iqCenter;
                    pthread_mutex_unlock(&g_state_mutex);

                    g_warned_ro_tune.store(0, std::memory_order_relaxed);

                    if (last_req > 0 && cur_iq_center != last_req) {
                        send_set_setting(SETTING_IQ_FREQUENCY, last_req);
                        g_afc_target_freq.store(last_req, std::memory_order_release);
                        g_afc_reset.store(1, std::memory_order_release);
                        g_afc_hz_disp.store(0, std::memory_order_relaxed);
                        g_reset_dsp.store(1, std::memory_order_release);
                        spyserver_clean_queue();
                    }
                }
            } else if (msg_type == MSG_UINT8_IQ || msg_type == MSG_INT16_IQ ||
                       msg_type == MSG_INT24_IQ || msg_type == MSG_FLOAT_IQ) {
                int64_t ign_until = g_iq_seq_ignore_until_ms.load(std::memory_order_acquire);
                if (!iq_seq_valid || (ign_until > 0 && now_ms() < ign_until)) {
                    iq_last_seq = seq_num;
                    iq_seq_valid = true;
                } else {
                    if (ign_until > 0) {
                        g_iq_seq_ignore_until_ms.store(0, std::memory_order_relaxed);
                    }
                    uint32_t diff = seq_num - iq_last_seq;
                    if (diff > 1u && diff < 100000u) {
                        g_iq_drops.fetch_add(diff - 1u, std::memory_order_relaxed);
                    }
                    iq_last_seq = seq_num;
                }
                process_iq_block(body.data(), body_size, msg_type, hdr_gain_db);
            } else if (msg_type == MSG_UINT8_FFT && body_size >= 16u) {
                process_fft_block(body.data(), body_size);
            }
        }

        pthread_mutex_lock(&g_tx_mutex);
        int fd = g_sock.exchange(-1, std::memory_order_acq_rel);
        pthread_mutex_unlock(&g_tx_mutex);
        if (fd >= 0) {
            close(fd);
        }

        if (g_stop.load(std::memory_order_relaxed) || exitflag) {
            break;
        }

        fprintf(stderr, "\nSpyServer: %s.\n", disc_err);
        g_fft_holdoff_until_ms.store(0, std::memory_order_release);
        g_fft_retune_ms.store(0, std::memory_order_release);
        clear_fft_state();
        pthread_mutex_lock(&g_state_mutex);
        g_fft_stream_active = 0;
        pthread_mutex_unlock(&g_state_mutex);
        g_rms.store(0, std::memory_order_relaxed);
        g_rx_bytes_total.store(0, std::memory_order_relaxed);
        g_rx_rate_reset.store(1, std::memory_order_release);
        g_latency_ms.store(-1, std::memory_order_release);
        g_sync_req_us.store(0, std::memory_order_release);
        g_iq_drops.store(0, std::memory_order_relaxed);
        g_iq_seq_ignore_until_ms.store(0, std::memory_order_release);
        g_oor_muted.store(0, std::memory_order_relaxed);
        g_afc_hz_disp.store(0, std::memory_order_relaxed);
        g_afc_reset.store(1, std::memory_order_release);
        g_ambe_reprobe_left.store(0, std::memory_order_relaxed);
        g_ambe_reprobe_at_ms.store(0, std::memory_order_relaxed);
        set_spyserver_error(disc_err);
        g_disconnected.store(1, std::memory_order_relaxed);
        pthread_mutex_lock(&g_ring_mutex);
        pthread_cond_broadcast(&g_ring_cond);
        pthread_mutex_unlock(&g_ring_mutex);

        if (g_cfg_ncurses) {
            g_next_retry_ms.store(now_ms() + SPYSERVER_RETRY_MS, std::memory_order_relaxed);
            continue;
        }
        break;
    }
    return NULL;
}

} // namespace

extern "C" {

void spyserver_open_stream(dsd_opts *opts)
{
    g_stop.store(0, std::memory_order_relaxed);
    g_disconnected.store(0, std::memory_order_relaxed);
    g_rx_bytes_total.store(0, std::memory_order_relaxed);
    g_rx_rate_reset.store(1, std::memory_order_release);
    g_latency_ms.store(-1, std::memory_order_release);
    g_sync_req_us.store(0, std::memory_order_release);
    g_iq_drops.store(0, std::memory_order_relaxed);
    g_iq_seq_ignore_until_ms.store(0, std::memory_order_release);
    g_reset_dsp.store(0, std::memory_order_relaxed);
    g_warned_ro_tune.store(0, std::memory_order_relaxed);
    g_regained_ctrl.store(0, std::memory_order_relaxed);
    g_ambe_reprobe_left.store(0, std::memory_order_relaxed);
    g_ambe_reprobe_at_ms.store(0, std::memory_order_relaxed);
    g_has_error.store(0, std::memory_order_relaxed);
    g_oor_muted.store(0, std::memory_order_relaxed);
    g_afc_hz_disp.store(0, std::memory_order_relaxed);
    g_afc_cache_enabled.store((opts != NULL && opts->analog_only == 1) ? 0 : 1, std::memory_order_release);
    g_afc_reset.store(1, std::memory_order_release);
    g_retrying.store(0, std::memory_order_relaxed);
    g_initial_connect.store(0, std::memory_order_relaxed);
    g_init_gain_applied = 0;
    g_retry_now_req.store(0, std::memory_order_relaxed);
    g_next_retry_ms.store(0, std::memory_order_relaxed);
    g_reconnect_sync_opts.store(0, std::memory_order_relaxed);

    snprintf(g_cfg_host, sizeof(g_cfg_host), "%s", opts->spyserver_hostname);
    g_cfg_port = opts->spyserver_portno;
    g_cfg_init_gain = opts->rtl_gain_value;
    g_cfg_ncurses = (opts->use_ncurses_terminal == 1) ? 1 : 0;

    int bw_hz = (opts->spyserver_bw_hz > 0)
                    ? opts->spyserver_bw_hz
                    : ((opts->rtl_bandwidth > 0) ? (opts->rtl_bandwidth * 1000) : 8000);
    if (bw_hz < 2000) bw_hz = 2000;
    if (bw_hz > 48000) bw_hz = 48000;
    opts->spyserver_bw_hz = bw_hz;
    opts->rtl_bandwidth = (bw_hz + 500) / 1000;

    pthread_mutex_lock(&g_state_mutex);
    g_error_msg[0] = '\0';
    g_fft_stream_active = 0;
    g_fft_anchor_mode = 0;
    g_anchor_center_freq = 0;
    g_bw_hz = bw_hz;
    g_csv_center_cfg = opts->spyserver_center_freq;
    g_csv_span_cfg = opts->spyserver_csv_span_hz;
    g_last_req_freq = opts->rtlsdr_center_freq;
    g_afc_target_freq.store(opts->rtlsdr_center_freq, std::memory_order_release);
    pthread_mutex_unlock(&g_state_mutex);
    g_fft_holdoff_until_ms.store(0, std::memory_order_release);
    g_fft_retune_ms.store(0, std::memory_order_release);
    clear_fft_state();

    g_started = 0;
    g_ring_r = g_ring_w = g_ring_count = 0;

    if (g_cfg_ncurses) {
        g_initial_connect.store(1, std::memory_order_relaxed);
        g_retrying.store(1, std::memory_order_relaxed);
        g_next_retry_ms.store(0, std::memory_order_relaxed);
        g_has_error.store(1, std::memory_order_release);
    } else {
        const char *err = "Connection failed or timed out";
        if (connect_and_handshake(false, &err) == 0) {
            pthread_mutex_lock(&g_state_mutex);
            opts->rtlsdr_center_freq = g_last_req_freq;
            int cur_gain = (int)g_sync.gain;
            pthread_mutex_unlock(&g_state_mutex);
            g_applied_gain = cur_gain;
            opts->rtl_gain_value = cur_gain;
            opts->rtl_gain_actual = cur_gain;
        } else {
            exit(1);
        }
    }

    if (pthread_create(&g_rx_thread, NULL, rx_thread_fn, NULL) != 0) {
        fprintf(stderr, "SpyServer: failed to create RX thread.\n");
        pthread_mutex_lock(&g_tx_mutex);
        int fd = g_sock.exchange(-1, std::memory_order_acq_rel);
        pthread_mutex_unlock(&g_tx_mutex);
        if (fd >= 0) {
            close(fd);
        }
        g_retrying.store(0, std::memory_order_release);
        g_initial_connect.store(0, std::memory_order_release);
        set_spyserver_error("Failed to create RX thread");
        if (g_cfg_ncurses && !exitflag) {
            return;
        }
        exit(1);
    }
    g_started = 1;
}

void spyserver_cleanup_stream(void)
{
    if (!g_started && g_sock.load(std::memory_order_acquire) < 0) {
        return;
    }

    if (g_sock.load(std::memory_order_acquire) >= 0) {
        send_stop_streaming_best_effort();
    }
    g_stop.store(1, std::memory_order_relaxed);
    int fd = g_sock.load(std::memory_order_acquire);
    if (fd >= 0) {
        shutdown(fd, SHUT_RDWR);
    }

    pthread_mutex_lock(&g_ring_mutex);
    pthread_cond_broadcast(&g_ring_cond);
    pthread_mutex_unlock(&g_ring_mutex);

    if (g_started) {
        pthread_join(g_rx_thread, NULL);
        g_started = 0;
    }
    pthread_mutex_lock(&g_tx_mutex);
    fd = g_sock.exchange(-1, std::memory_order_acq_rel);
    pthread_mutex_unlock(&g_tx_mutex);
    if (fd >= 0) {
        close(fd);
    }
    g_rx_bytes_total.store(0, std::memory_order_relaxed);
    g_rx_rate_reset.store(1, std::memory_order_release);
    g_latency_ms.store(-1, std::memory_order_release);
    g_sync_req_us.store(0, std::memory_order_release);
    g_iq_drops.store(0, std::memory_order_relaxed);
    g_iq_seq_ignore_until_ms.store(0, std::memory_order_release);
}

void spyserver_sighandler(void)
{
    g_stop.store(1, std::memory_order_relaxed);
    int fd = g_sock.load(std::memory_order_relaxed);
    if (fd >= 0) {
        shutdown(fd, SHUT_RDWR);
    }
}

int spyserver_get_sample(int16_t *sample, dsd_opts *opts, dsd_state *state)
{
    if (g_reconnect_sync_opts.exchange(0, std::memory_order_acq_rel)) {
        pthread_mutex_lock(&g_state_mutex);
        int srv_gain = (int)g_sync.gain;
        uint32_t last_req = g_last_req_freq;
        pthread_mutex_unlock(&g_state_mutex);
        g_applied_gain = srv_gain;
        opts->rtl_gain_value = srv_gain;
        opts->rtl_gain_actual = srv_gain;
        if (opts->rtlsdr_center_freq == 0 && last_req > 0) {
            opts->rtlsdr_center_freq = last_req;
        }
        if (opts->rigctl_mirror == 1 && opts->rigctl_mirror_last_freq == 0 && opts->rtlsdr_center_freq > 0) {
            rigctl_mirror_tune(opts, (long int)opts->rtlsdr_center_freq);
        }
    }

    if (g_has_error.load(std::memory_order_acquire)) {
        if (opts->use_ncurses_terminal == 1 && !exitflag && !g_stop.load(std::memory_order_relaxed)) {
            emit_err_silence(sample);
            return 0;
        }
        return -1;
    }

    if (g_ambe_reprobe_left.load(std::memory_order_acquire) > 0) {
        static int ambe_reprobe_tick = 0;
        if (++ambe_reprobe_tick >= 480) {
            ambe_reprobe_tick = 0;
            if (!spyserver_can_control() || g_has_error.load(std::memory_order_acquire) ||
                opts == NULL || state == NULL || ambe_hw_is_active()) {
                g_ambe_reprobe_left.store(0, std::memory_order_relaxed);
                g_ambe_reprobe_at_ms.store(0, std::memory_order_relaxed);
            } else {
                int64_t tnow = now_ms();
                if (tnow >= g_ambe_reprobe_at_ms.load(std::memory_order_relaxed)) {
                    int rc = ambe_hw_try_reconnect(opts, state);
                    if (rc > 0) {
                        g_ambe_reprobe_left.store(0, std::memory_order_relaxed);
                        g_ambe_reprobe_at_ms.store(0, std::memory_order_relaxed);
                        spyserver_clean_queue();
                    } else if (rc < 0) {
                        g_ambe_reprobe_left.store(0, std::memory_order_relaxed);
                        g_ambe_reprobe_at_ms.store(0, std::memory_order_relaxed);
                    } else {
                        int left = g_ambe_reprobe_left.load(std::memory_order_relaxed) - 1;
                        if (left > 0) {
                            g_ambe_reprobe_at_ms.store(tnow + 1000, std::memory_order_relaxed);
                            g_ambe_reprobe_left.store(left, std::memory_order_release);
                        } else {
                            g_ambe_reprobe_left.store(0, std::memory_order_relaxed);
                            g_ambe_reprobe_at_ms.store(0, std::memory_order_relaxed);
                        }
                    }
                }
            }
        }
    }

    // Sync live gain state & forward manual ncurses g/G changes
    pthread_mutex_lock(&g_state_mutex);
    uint32_t max_gain = g_dev.maxGainIdx;
    bool can_ctrl = (g_sync.canControl != 0);
    int srv_gain = (int)g_sync.gain;
    pthread_mutex_unlock(&g_state_mutex);

    if (opts->rtl_gain_value != g_applied_gain) {
        int want = opts->rtl_gain_value;
        if (want < 0) want = 0;
        if (want > (int)max_gain) want = (int)max_gain;
        if (can_ctrl) {
            send_set_setting(SETTING_GAIN, (uint32_t)want);
            pthread_mutex_lock(&g_state_mutex);
            g_sync.gain = (uint32_t)want;
            pthread_mutex_unlock(&g_state_mutex);
            g_applied_gain = want;
            opts->rtl_gain_value = want;
            opts->rtl_gain_actual = want;
        } else {
            g_applied_gain = srv_gain;
            opts->rtl_gain_value = srv_gain;
            opts->rtl_gain_actual = srv_gain;
        }
    } else if (!can_ctrl && srv_gain != g_applied_gain) {
        g_applied_gain = srv_gain;
        opts->rtl_gain_value = srv_gain;
        opts->rtl_gain_actual = srv_gain;
    } else {
        opts->rtl_gain_actual = srv_gain;
    }

    pthread_mutex_lock(&g_ring_mutex);
    while (g_ring_count == 0) {
        if (exitflag || g_stop.load(std::memory_order_relaxed)) {
            pthread_mutex_unlock(&g_ring_mutex);
            return -1;
        }
        if (g_has_error.load(std::memory_order_acquire) || g_disconnected.load(std::memory_order_relaxed)) {
            pthread_mutex_unlock(&g_ring_mutex);
            if (opts->use_ncurses_terminal == 1) {
                emit_err_silence(sample);
                return 0;
            }
            return -1;
        }
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += 10000000L; // 10 ms
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec += 1;
            ts.tv_nsec -= 1000000000L;
        }
        pthread_cond_timedwait(&g_ring_cond, &g_ring_mutex, &ts);
    }

    *sample = g_ring[g_ring_r];
    g_ring_r = (g_ring_r + 1u) & RING_MASK;
    g_ring_count--;
    pthread_mutex_unlock(&g_ring_mutex);
    if (g_oor_muted.load(std::memory_order_acquire)) {
        *sample = 0;
    }
    return 0;
}

void spyserver_tune(dsd_opts *opts, long int frequency)
{
    trunk_update_filter_for_freq(frequency);
    if (opts != NULL) {
        g_afc_cache_enabled.store((opts->analog_only == 1) ? 0 : 1, std::memory_order_release);
    }

    uint32_t freq_u32 = (frequency > 0) ? (uint32_t)frequency : 0u;
    opts->rtlsdr_center_freq = freq_u32;

    pthread_mutex_lock(&g_state_mutex);
    if (freq_u32 > 0) {
        g_last_req_freq = freq_u32;
    }
    update_oor_muted_locked();
    bool can_ctrl = (g_sync.canControl != 0);
    uint32_t min_iq = g_sync.minIqCenter;
    uint32_t max_iq = g_sync.maxIqCenter;
    pthread_mutex_unlock(&g_state_mutex);

    bool oor_muted = (g_oor_muted.load(std::memory_order_acquire) != 0);
    if (oor_muted) {
        g_rms.store(0, std::memory_order_relaxed);
    }

    if (g_has_error.load(std::memory_order_acquire) ||
        can_ctrl || freq_u32 == 0 || min_iq == 0 || max_iq <= min_iq ||
        (freq_u32 >= min_iq && freq_u32 <= max_iq)) {
        g_warned_ro_tune.store(0, std::memory_order_relaxed);
    } else if (!g_warned_ro_tune.exchange(1, std::memory_order_relaxed)) {
        fprintf(stderr,
                "\nSpyServer: WARNING - read-only server, %.6f MHz is outside allowed IQ window %.6f..%.6f MHz.\n",
                (double)freq_u32 / 1e6,
                (double)min_iq / 1e6,
                (double)max_iq / 1e6);
    }

    if (g_sock.load(std::memory_order_acquire) >= 0 && freq_u32 > 0 && !oor_muted) {
        bool send_fft = false;
        uint32_t fft_target = freq_u32;
        if (can_ctrl) {
            bool need_recenter = false;
            bool fft_active = false;
            pthread_mutex_lock(&g_state_mutex);
            uint32_t half_bw = (g_dev.maxBandwidth > 100000u)
                                   ? (g_dev.maxBandwidth / 2u - 50000u)
                                   : (g_dev.maxBandwidth / 2u);
            uint32_t cur_center = g_fft_anchor_mode ? g_anchor_center_freq : g_tracked_dev_center;
            uint32_t diff = (freq_u32 > cur_center)
                                ? (freq_u32 - cur_center)
                                : (cur_center - freq_u32);
            need_recenter = (diff > half_bw);
            fft_active = (g_fft_stream_active != 0);
            pthread_mutex_unlock(&g_state_mutex);
            if (need_recenter) {
                if (fft_active) {
                    begin_fft_retune_holdoff();
                }
                pthread_mutex_lock(&g_state_mutex);
                uint32_t new_center = freq_u32;
                bool use_anchor = false;
                if (g_fft_stream_active != 0 &&
                    compute_cluster_center_locked(freq_u32, g_dev.maxBandwidth, &new_center, NULL)) {
                    use_anchor = true;
                } else {
                    new_center = freq_u32;
                }
                g_fft_anchor_mode = use_anchor ? 1 : 0;
                g_anchor_center_freq = use_anchor ? new_center : 0u;
                g_tracked_dev_center = new_center;
                if (g_fft_stream_active) {
                    send_fft = true;
                    fft_target = new_center;
                }
                pthread_mutex_unlock(&g_state_mutex);
            }
        }
        if (send_fft) {
            send_set_setting(SETTING_FFT_FREQUENCY, fft_target);
            send_set_setting(SETTING_IQ_FREQUENCY, freq_u32);
            begin_fft_retune_holdoff();
        } else {
            send_set_setting(SETTING_IQ_FREQUENCY, freq_u32);
        }
    }

    if (freq_u32 > 0) {
        g_afc_target_freq.store(freq_u32, std::memory_order_release);
    }
    if (oor_muted || freq_u32 == 0) {
        g_cur_snr_db.store(-1, std::memory_order_relaxed);
        g_cur_fast_snr_db.store(-1, std::memory_order_relaxed);
    } else {
        pthread_mutex_lock(&g_fft_mutex);
        int snr = fft_snr_for_freq_locked(freq_u32, false);
        int fsnr = fft_snr_for_freq_locked(freq_u32, true);
        pthread_mutex_unlock(&g_fft_mutex);
        g_cur_snr_db.store(snr, std::memory_order_relaxed);
        g_cur_fast_snr_db.store(fsnr, std::memory_order_relaxed);
    }
    g_reset_dsp.store(1, std::memory_order_release);
    spyserver_clean_queue();
}

long int spyserver_return_rms(void)
{
    return g_rms.load(std::memory_order_relaxed);
}

void spyserver_clean_queue(void)
{
    pthread_mutex_lock(&g_ring_mutex);
    g_ring_r = 0;
    g_ring_w = 0;
    g_ring_count = 0;
    pthread_mutex_unlock(&g_ring_mutex);
}

int spyserver_get_max_gain(void)
{
    pthread_mutex_lock(&g_state_mutex);
    int mx = (int)g_dev.maxGainIdx;
    pthread_mutex_unlock(&g_state_mutex);
    return mx;
}

int spyserver_can_control(void)
{
    if (g_has_error.load(std::memory_order_acquire)) {
        return 0;
    }
    pthread_mutex_lock(&g_state_mutex);
    int cc = (g_sync.canControl != 0) ? 1 : 0;
    pthread_mutex_unlock(&g_state_mutex);
    return cc;
}

const char *spyserver_stream_mode_name(void)
{
    pthread_mutex_lock(&g_state_mutex);
    int mode = g_fft_stream_active;
    pthread_mutex_unlock(&g_state_mutex);
    return mode ? "FFT+IQ" : "IQ";
}

const char *spyserver_iq_fmt_name(void)
{
    pthread_mutex_lock(&g_state_mutex);
    uint32_t f = g_iq_fmt;
    pthread_mutex_unlock(&g_state_mutex);
    return iq_fmt_name(f);
}

uint32_t spyserver_get_rx_bps(void)
{
    static uint64_t prev_bytes = 0;
    static int64_t prev_ms = 0;
    static uint32_t cur_bps = 0;

    uint64_t total = g_rx_bytes_total.load(std::memory_order_relaxed);
    int64_t now = now_ms();

    if (g_rx_rate_reset.exchange(0, std::memory_order_acq_rel) || prev_ms == 0 || total < prev_bytes) {
        prev_bytes = total;
        prev_ms = now;
        cur_bps = 0;
        return 0u;
    }

    int64_t dt = now - prev_ms;
    if (dt >= 1000) {
        uint64_t delta = total - prev_bytes;
        uint64_t rate = (delta * 1000ULL) / (uint64_t)dt;
        cur_bps = (rate > UINT32_MAX) ? UINT32_MAX : (uint32_t)rate;
        prev_bytes = total;
        prev_ms = now;
    } else if (cur_bps == 0 && dt >= 250 && total > prev_bytes) {
        uint64_t delta = total - prev_bytes;
        uint64_t rate = (delta * 1000ULL) / (uint64_t)dt;
        cur_bps = (rate > UINT32_MAX) ? UINT32_MAX : (uint32_t)rate;
    }
    return cur_bps;
}

void spyserver_get_rates(uint32_t *dev_sr_out, uint32_t *iq_sr_out)
{
    pthread_mutex_lock(&g_state_mutex);
    uint32_t dev_sr = g_dev.maxSampleRate;
    uint32_t iq_sr = (g_fs_iq > 0.0) ? (uint32_t)(g_fs_iq + 0.5) : 0u;
    pthread_mutex_unlock(&g_state_mutex);
    if (dev_sr_out) {
        *dev_sr_out = dev_sr;
    }
    if (iq_sr_out) {
        *iq_sr_out = iq_sr;
    }
}

int spyserver_get_latency_ms(void)
{
    return g_latency_ms.load(std::memory_order_acquire);
}

uint32_t spyserver_get_iq_drops(void)
{
    return g_iq_drops.load(std::memory_order_relaxed);
}

uint32_t spyserver_get_center_freq(void)
{
    pthread_mutex_lock(&g_state_mutex);
    uint32_t c = g_tracked_dev_center;
    pthread_mutex_unlock(&g_state_mutex);
    return c;
}

void spyserver_set_csv_freqs(const uint32_t *freqs, int count)
{
    std::vector<uint32_t> cleaned;
    if (freqs != NULL && count > 0) {
        cleaned.reserve((size_t)count);
        for (int i = 0; i < count; i++) {
            if (freqs[i] > 1000000u) {
                cleaned.push_back(freqs[i]);
            }
        }
        std::sort(cleaned.begin(), cleaned.end());
        cleaned.erase(std::unique(cleaned.begin(), cleaned.end()), cleaned.end());
    }
    pthread_mutex_lock(&g_state_mutex);
    g_csv_freqs.swap(cleaned);
    pthread_mutex_unlock(&g_state_mutex);
}

int spyserver_freq_out_of_range(uint32_t freq_hz, uint32_t *min_hz, uint32_t *max_hz)
{
    pthread_mutex_lock(&g_state_mutex);
    uint32_t win_min = 0;
    uint32_t win_max = 0;
    if (g_sync.canControl == 0 &&
        g_sync.minIqCenter > 0 &&
        g_sync.maxIqCenter > g_sync.minIqCenter) {
        win_min = g_sync.minIqCenter;
        win_max = g_sync.maxIqCenter;
        if (g_tracked_dev_center > 0 && g_dev.maxBandwidth > 0) {
            uint32_t half_bw = g_dev.maxBandwidth / 2u;
            uint32_t iq_margin = (uint32_t)(g_fs_iq * 0.4);
            if (half_bw > iq_margin) {
                half_bw -= iq_margin;
            }
            uint32_t calc_min = (g_tracked_dev_center > half_bw) ? (g_tracked_dev_center - half_bw) : 0u;
            uint32_t calc_max = g_tracked_dev_center + half_bw;
            if (calc_min < win_max && calc_max > win_min) {
                if (calc_min > win_min) win_min = calc_min;
                if (calc_max < win_max) win_max = calc_max;
            }
        }
    } else if (g_tracked_dev_center > 0 && g_dev.maxBandwidth > 0) {
        uint32_t half_bw = g_dev.maxBandwidth / 2u;
        uint32_t iq_margin = (uint32_t)(g_fs_iq * 0.4);
        if (half_bw > iq_margin) {
            half_bw -= iq_margin;
        }
        win_min = (g_tracked_dev_center > half_bw) ? (g_tracked_dev_center - half_bw) : 0u;
        win_max = g_tracked_dev_center + half_bw;
    }
    if (min_hz) *min_hz = win_min;
    if (max_hz) *max_hz = win_max;
    int oor = (g_sync.canControl == 0 &&
               g_sync.minIqCenter > 0 &&
               g_sync.maxIqCenter > g_sync.minIqCenter &&
               freq_hz > 0 &&
               (freq_hz < g_sync.minIqCenter || freq_hz > g_sync.maxIqCenter))
                  ? 1
                  : 0;
    pthread_mutex_unlock(&g_state_mutex);
    return oor;
}

int spyserver_get_error(char *buf, size_t buf_sz, int *retrying_out, int *retry_in_sec_out)
{
    if (!g_has_error.load(std::memory_order_acquire)) {
        if (buf && buf_sz > 0) {
            buf[0] = '\0';
        }
        if (retrying_out) *retrying_out = 0;
        if (retry_in_sec_out) *retry_in_sec_out = 0;
        return 0;
    }
    int initial = g_initial_connect.load(std::memory_order_acquire);
    int retrying = g_retrying.load(std::memory_order_acquire);
    if (initial) {
        if (buf && buf_sz > 0) {
            buf[0] = '\0';
        }
        if (retrying_out) *retrying_out = 2;
        if (retry_in_sec_out) *retry_in_sec_out = 0;
        return 1;
    }
    if (buf && buf_sz > 0) {
        pthread_mutex_lock(&g_state_mutex);
        snprintf(buf, buf_sz, "%s", g_error_msg);
        pthread_mutex_unlock(&g_state_mutex);
    }
    if (retrying_out) *retrying_out = retrying;
    if (retry_in_sec_out) {
        if (retrying) {
            *retry_in_sec_out = 0;
        } else {
            int64_t next_ms = g_next_retry_ms.load(std::memory_order_relaxed);
            int64_t rem = next_ms - now_ms();
            *retry_in_sec_out = (rem > 0) ? (int)((rem + 999) / 1000) : 0;
        }
    }
    return 1;
}

void spyserver_retry_now(void)
{
    if (g_retrying.load(std::memory_order_acquire)) {
        return;
    }
    g_retry_now_req.store(1, std::memory_order_release);
    g_next_retry_ms.store(0, std::memory_order_release);
}

int spyserver_get_afc_enabled(void)
{
    return g_afc_enabled.load(std::memory_order_acquire);
}

void spyserver_set_afc_enabled(int enabled)
{
    int en = enabled ? 1 : 0;
    g_afc_enabled.store(en, std::memory_order_release);
    if (!en) {
        g_afc_reset.store(1, std::memory_order_release);
        g_afc_hz_disp.store(0, std::memory_order_relaxed);
    }
}

void spyserver_reset_afc(void)
{
    g_afc_reset.store(1, std::memory_order_release);
    g_afc_hz_disp.store(0, std::memory_order_relaxed);
}

int spyserver_get_afc_hz(void)
{
    if (g_has_error.load(std::memory_order_acquire) ||
        g_oor_muted.load(std::memory_order_acquire) ||
        !g_afc_enabled.load(std::memory_order_acquire)) {
        return 0;
    }
    return g_afc_hz_disp.load(std::memory_order_relaxed);
}

int spyserver_get_snr_db(void)
{
    if (g_has_error.load(std::memory_order_acquire) ||
        g_oor_muted.load(std::memory_order_acquire)) {
        return -1;
    }
    pthread_mutex_lock(&g_fft_mutex);
    bool stale = (g_fft_last_ms == 0 || (now_ms() - g_fft_last_ms) > FFT_STALE_MS);
    pthread_mutex_unlock(&g_fft_mutex);
    if (stale) {
        return -1;
    }
    return g_cur_snr_db.load(std::memory_order_relaxed);
}

int spyserver_get_fast_snr_db(void)
{
    if (g_has_error.load(std::memory_order_acquire) ||
        g_oor_muted.load(std::memory_order_acquire)) {
        return -1;
    }
    pthread_mutex_lock(&g_fft_mutex);
    bool stale = (g_fft_last_ms == 0 || (now_ms() - g_fft_last_ms) > FFT_STALE_MS);
    pthread_mutex_unlock(&g_fft_mutex);
    if (stale) {
        return -1;
    }
    return g_cur_fast_snr_db.load(std::memory_order_relaxed);
}

int spyserver_fft_retuning(void)
{
    if (g_has_error.load(std::memory_order_acquire) ||
        g_oor_muted.load(std::memory_order_acquire)) {
        return 0;
    }
    int64_t t = g_fft_retune_ms.load(std::memory_order_acquire);
    if (t <= 0) {
        return 0;
    }
    return ((now_ms() - t) < 500) ? 1 : 0;
}

int spyserver_get_freq_snr_db(uint32_t freq_hz)
{
    if (g_has_error.load(std::memory_order_acquire) || freq_hz == 0) {
        return -1;
    }
    pthread_mutex_lock(&g_fft_mutex);
    int snr = fft_snr_for_freq_locked(freq_hz, false);
    pthread_mutex_unlock(&g_fft_mutex);
    return snr;
}

int spyserver_get_fast_freq_snr_db(uint32_t freq_hz)
{
    if (g_has_error.load(std::memory_order_acquire) || freq_hz == 0) {
        return -1;
    }
    pthread_mutex_lock(&g_fft_mutex);
    int snr = fft_snr_for_freq_locked(freq_hz, true);
    pthread_mutex_unlock(&g_fft_mutex);
    return snr;
}

int spyserver_get_spectrum(uint8_t *out_levels, int num_cols, uint32_t *start_hz_out, uint32_t *end_hz_out)
{
    if (out_levels == NULL || num_cols <= 0 || g_has_error.load(std::memory_order_acquire)) {
        return 0;
    }
    pthread_mutex_lock(&g_fft_mutex);
    if (g_fft_count < 16u || g_fft_center_hz == 0 || g_fft_span_hz == 0 ||
        g_fft_last_ms == 0 || (now_ms() - g_fft_last_ms) > FFT_STALE_MS) {
        pthread_mutex_unlock(&g_fft_mutex);
        return 0;
    }
    for (int c = 0; c < num_cols; c++) {
        uint32_t b_start = (uint32_t)(((uint64_t)c * g_fft_count) / (uint64_t)num_cols);
        uint32_t b_end = (uint32_t)(((uint64_t)(c + 1) * g_fft_count) / (uint64_t)num_cols);
        if (b_end <= b_start) b_end = b_start + 1u;
        if (b_end > g_fft_count) b_end = g_fft_count;
        float max_diff = 0.0f;
        for (uint32_t b = b_start; b < b_end; b++) {
            float d = g_fft_bins[b] - g_fft_local_floor[b];
            if (d > max_diff) max_diff = d;
        }
        double snr_db = (double)max_diff * ((double)FFT_DB_RANGE / 255.0);
        int lvl = (snr_db <= 3.0) ? 0 : ((int)((snr_db - 3.0) / 6.0) + 1);
        if (lvl < 0) lvl = 0;
        if (lvl > 7) lvl = 7;
        out_levels[c] = (uint8_t)lvl;
    }
    if (start_hz_out) {
        *start_hz_out = (g_fft_center_hz > g_fft_span_hz / 2u)
                            ? (g_fft_center_hz - g_fft_span_hz / 2u)
                            : 0u;
    }
    if (end_hz_out) {
        *end_hz_out = g_fft_center_hz + g_fft_span_hz / 2u;
    }
    pthread_mutex_unlock(&g_fft_mutex);
    return 1;
}

} // extern "C"
