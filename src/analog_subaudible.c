/*
 * analog_subaudible.c
 * Real-time CTCSS (50 standard EIA/PMR446 tones) and DCS (104 standard TIA-603
 * octal codes, canonical Normal) decoder for raw 48 kHz FM discriminator audio.
 */

#include "dsd.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SUBAUD_FS_IN    48000.0f
#define SUBAUD_DECIM1   10
#define SUBAUD_FS_MID   4800.0f
#define SUBAUD_DECIM2   6
#define SUBAUD_FS_LOW   800.0f
#define SUBAUD_LPF_FC   275.0f

#define CTCSS_COUNT     50
#define CTCSS_WIN_LEN   400
#define CTCSS_HOP_LEN   80

#define VOICE_FADE_IN_SAMPLES 240

#define DCS_COUNT       104
#define DCS_BIT_RATE    134.4f
#define DCS_POLY_MSB    0xC75u

static const float k_ctcss_tones[CTCSS_COUNT] = {
   67.0f,  69.3f,  71.9f,  74.4f,  77.0f,  79.7f,  82.5f,  85.4f,  88.5f,  91.5f,
   94.8f,  97.4f, 100.0f, 103.5f, 107.2f, 110.9f, 114.8f, 118.8f, 123.0f, 127.3f,
  131.8f, 136.5f, 141.3f, 146.2f, 151.4f, 156.7f, 159.8f, 162.2f, 165.5f, 167.9f,
  171.3f, 173.8f, 177.3f, 179.9f, 183.5f, 186.2f, 189.9f, 192.8f, 196.6f, 199.5f,
  203.5f, 206.5f, 210.7f, 218.1f, 225.7f, 229.1f, 233.6f, 241.8f, 250.3f, 254.1f
};

static const uint16_t k_dcs_codes[DCS_COUNT] = {
  0023, 0025, 0026, 0031, 0032, 0036, 0043, 0047, 0051, 0053, 0054, 0065, 0071, 0072, 0073, 0074,
  0114, 0115, 0116, 0122, 0125, 0131, 0132, 0134, 0143, 0145, 0152, 0155, 0156, 0162, 0165, 0172,
  0174, 0205, 0212, 0223, 0225, 0226, 0243, 0244, 0245, 0246, 0251, 0252, 0255, 0261, 0263, 0265,
  0266, 0271, 0274, 0306, 0311, 0315, 0325, 0331, 0332, 0343, 0346, 0351, 0356, 0364, 0365, 0371,
  0411, 0412, 0413, 0423, 0431, 0432, 0445, 0446, 0452, 0454, 0455, 0462, 0464, 0465, 0466, 0503,
  0506, 0516, 0523, 0526, 0532, 0546, 0565, 0606, 0612, 0624, 0627, 0631, 0632, 0654, 0662, 0664,
  0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754
};

typedef struct {
  double b0, b1, b2, a1, a2;
  double z1, z2;
} subaud_biquad_t;

static int      s_inited = 0;
static uint32_t s_dcs_cw[DCS_COUNT];
static float    s_ctcss_coeff[CTCSS_COUNT];
static float    s_hann[CTCSS_WIN_LEN];
static subaud_biquad_t s_lpf[3];
static subaud_biquad_t s_voice_hpf[2];
static subaud_biquad_t s_voice_lpf[2];
static subaud_biquad_t s_ctcss_notch;
static float    s_notch_hz = 0.0f;
static double   s_notch_mix = 0.0;
static double   s_deemph_b0 = 0.0;
static double   s_deemph_a1 = 0.0;
static double   s_deemph_x1 = 0.0;
static double   s_deemph_y1 = 0.0;
static double   s_dc_b = 1.0;
static double   s_dc_a = 0.0;
static double   s_dc_x1 = 0.0;
static double   s_dc_y1 = 0.0;
static int      s_prev_squelch_open = 0;
static int      s_fade_in_pos = VOICE_FADE_IN_SAMPLES;

/* Decimation state */
static float s_decim1_acc = 0.0f;
static int   s_decim1_cnt = 0;
static int   s_decim2_cnt = 0;

/* CTCSS state */
static float s_ctcss_hpf_x = 0.0f;
static float s_ctcss_hpf_y = 0.0f;
static float s_ctcss_ring[CTCSS_WIN_LEN];
static int   s_ctcss_pos = 0;
static int   s_ctcss_filled = 0;
static int   s_ctcss_hop = 0;
static int   s_ctcss_cand_idx = -1;
static int   s_ctcss_miss_cnt = 0;

/* DCS state */
static float    s_dcs_dc = 0.0f;
static int      s_dcs_dc_cnt = 0;
static float    s_dcs_pwr = 0.0f;
static float    s_dcs_prev_d = 0.0f;
static float    s_dcs_phase = 0.0f;
static float    s_dcs_bit_acc = 0.0f;
static uint32_t s_dcs_sr = 0;
static int      s_dcs_bits_total = 0;
static int      s_dcs_cand_idx = -1;
static int      s_dcs_bits_since_cand = 0;
static int      s_dcs_confirm_cnt = 0;
static int      s_dcs_bits_since_lock = 0;

/* Squelch hangover & logging deduplication */
static int s_squelch_closed_chunks = 0;
static int s_logged_type = 0;
static int s_logged_code = 0;
static float s_logged_ctcss = 0.0f;

static uint32_t
dcs_golay23_encode (uint16_t oct_code)
{
  uint32_t msg = 0x800u | ((uint32_t)oct_code & 0x1FFu);
  uint32_t rem = msg;
  for (int i = 0; i < 12; i++)
  {
    if (rem & 1u)
      rem ^= DCS_POLY_MSB;
    rem >>= 1;
  }
  return ((rem << 12) | msg) & 0x7FFFFFu;
}

static void
subaud_biquad_init_lpf (subaud_biquad_t * bq, double fc, double fs, double q)
{
  double k = tan (M_PI * fc / fs);
  double k2 = k * k;
  double norm = 1.0 / (1.0 + k / q + k2);
  bq->b0 = k2 * norm;
  bq->b1 = 2.0 * bq->b0;
  bq->b2 = bq->b0;
  bq->a1 = 2.0 * (k2 - 1.0) * norm;
  bq->a2 = (1.0 - k / q + k2) * norm;
  bq->z1 = 0.0;
  bq->z2 = 0.0;
}

static void
subaud_biquad_init_hpf (subaud_biquad_t * bq, double fc, double fs, double q)
{
  double k = tan (M_PI * fc / fs);
  double k2 = k * k;
  double norm = 1.0 / (1.0 + k / q + k2);
  bq->b0 = norm;
  bq->b1 = -2.0 * norm;
  bq->b2 = norm;
  bq->a1 = 2.0 * (k2 - 1.0) * norm;
  bq->a2 = (1.0 - k / q + k2) * norm;
  bq->z1 = 0.0;
  bq->z2 = 0.0;
}

static void
subaud_biquad_init_notch (subaud_biquad_t * bq, double fc, double fs, double q)
{
  double k = tan (M_PI * fc / fs);
  double k2 = k * k;
  double norm = 1.0 / (1.0 + k / q + k2);
  bq->b0 = (1.0 + k2) * norm;
  bq->b1 = 2.0 * (k2 - 1.0) * norm;
  bq->b2 = bq->b0;
  bq->a1 = bq->b1;
  bq->a2 = (1.0 - k / q + k2) * norm;
  bq->z1 = 0.0;
  bq->z2 = 0.0;
}

static void
subaud_reset_voice_filters (void)
{
  for (int i = 0; i < 2; i++)
  {
    s_voice_hpf[i].z1 = 0.0;
    s_voice_hpf[i].z2 = 0.0;
    s_voice_lpf[i].z1 = 0.0;
    s_voice_lpf[i].z2 = 0.0;
  }
  s_ctcss_notch.z1 = 0.0;
  s_ctcss_notch.z2 = 0.0;
  s_notch_hz = 0.0f;
  s_notch_mix = 0.0;
  s_deemph_x1 = 0.0;
  s_deemph_y1 = 0.0;
  s_dc_x1 = 0.0;
  s_dc_y1 = 0.0;
  s_fade_in_pos = 0;
}

static inline double
subaud_biquad_step (subaud_biquad_t * bq, double x)
{
  double y = bq->b0 * x + bq->z1;
  bq->z1 = bq->b1 * x - bq->a1 * y + bq->z2;
  bq->z2 = bq->b2 * x - bq->a2 * y;
  return y;
}

static void
subaud_init_tables (void)
{
  if (s_inited)
    return;
  for (int i = 0; i < DCS_COUNT; i++)
    s_dcs_cw[i] = dcs_golay23_encode (k_dcs_codes[i]);
  for (int k = 0; k < CTCSS_COUNT; k++)
    s_ctcss_coeff[k] = 2.0f * cosf (2.0f * (float)M_PI * k_ctcss_tones[k] / SUBAUD_FS_LOW);
  for (int n = 0; n < CTCSS_WIN_LEN; n++)
    s_hann[n] = 0.5f * (1.0f - cosf (2.0f * (float)M_PI * (float)n / (float)(CTCSS_WIN_LEN - 1)));
  subaud_biquad_init_lpf (&s_lpf[0], SUBAUD_LPF_FC, SUBAUD_FS_MID, 0.51763809);
  subaud_biquad_init_lpf (&s_lpf[1], SUBAUD_LPF_FC, SUBAUD_FS_MID, 0.70710678);
  subaud_biquad_init_lpf (&s_lpf[2], SUBAUD_LPF_FC, SUBAUD_FS_MID, 1.93185165);
  subaud_biquad_init_hpf (&s_voice_hpf[0], 260.0, SUBAUD_FS_IN, 0.54119610);
  subaud_biquad_init_hpf (&s_voice_hpf[1], 260.0, SUBAUD_FS_IN, 1.30656296);
  subaud_biquad_init_lpf (&s_voice_lpf[0], 3400.0, SUBAUD_FS_IN, 0.54119610);
  subaud_biquad_init_lpf (&s_voice_lpf[1], 3400.0, SUBAUD_FS_IN, 1.30656296);
  double k_de = tan (M_PI * 212.2066 / SUBAUD_FS_IN);
  double k_1k = tan (M_PI * 1000.0 / SUBAUD_FS_IN);
  double norm_1k = sqrt (1.0 + (k_1k / k_de) * (k_1k / k_de)) * 0.75;
  s_deemph_b0 = (k_de / (1.0 + k_de)) * norm_1k;
  s_deemph_a1 = (k_de - 1.0) / (1.0 + k_de);
  double k_dc = tan (M_PI * 25.0 / SUBAUD_FS_IN);
  s_dc_b = 1.0 / (1.0 + k_dc);
  s_dc_a = (1.0 - k_dc) / (1.0 + k_dc);
  s_inited = 1;
}

static int
subaud_popcount23 (uint32_t v)
{
  v &= 0x7FFFFFu;
#if defined(__GNUC__) || defined(__clang__)
  return __builtin_popcount (v);
#else
  int c = 0;
  while (v)
  {
    v &= (v - 1u);
    c++;
  }
  return c;
#endif
}

static void
subaud_log_detection (dsd_opts * opts, dsd_state * state)
{
  if (state == NULL || state->analog_tone_type == 0)
    return;
  if (state->analog_tone_type == s_logged_type &&
      ((state->analog_tone_type == 1 && fabsf (state->analog_ctcss_hz - s_logged_ctcss) < 0.05f) ||
       (state->analog_tone_type >= 2 && state->analog_dcs_code == s_logged_code)))
    return;

  s_logged_type = state->analog_tone_type;
  s_logged_ctcss = state->analog_ctcss_hz;
  s_logged_code = state->analog_dcs_code;

  long int cur_f = trunk_get_current_freq (opts, state);
  char * timestr = getTimeC();
  if (state->analog_tone_type == 1)
  {
    if (cur_f > 0)
      fprintf (stderr, "%s [ANALOG] %.06lf MHz; CTCSS: %.1f Hz\n",
               timestr ? timestr : "", (double)cur_f / 1000000.0, state->analog_ctcss_hz);
    else
      fprintf (stderr, "%s [ANALOG] CTCSS: %.1f Hz\n",
               timestr ? timestr : "", state->analog_ctcss_hz);
  }
  else
  {
    char pol = (state->analog_tone_type == 3) ? 'I' : 'N';
    if (cur_f > 0)
      fprintf (stderr, "%s [ANALOG] %.06lf MHz; DCS: D%03o%c\n",
               timestr ? timestr : "", (double)cur_f / 1000000.0, state->analog_dcs_code, pol);
    else
      fprintf (stderr, "%s [ANALOG] DCS: D%03o%c\n",
               timestr ? timestr : "", state->analog_dcs_code, pol);
  }
  if (timestr != NULL)
    free (timestr);
}

void
analog_subaudible_reset (dsd_state * state)
{
  subaud_init_tables();
  for (int i = 0; i < 3; i++)
  {
    s_lpf[i].z1 = 0.0;
    s_lpf[i].z2 = 0.0;
  }
  subaud_reset_voice_filters();
  s_prev_squelch_open = 0;
  s_decim1_acc = 0.0f;
  s_decim1_cnt = 0;
  s_decim2_cnt = 0;

  s_ctcss_hpf_x = 0.0f;
  s_ctcss_hpf_y = 0.0f;
  memset (s_ctcss_ring, 0, sizeof (s_ctcss_ring));
  s_ctcss_pos = 0;
  s_ctcss_filled = 0;
  s_ctcss_hop = 0;
  s_ctcss_cand_idx = -1;
  s_ctcss_miss_cnt = 0;

  s_dcs_dc = 0.0f;
  s_dcs_dc_cnt = 0;
  s_dcs_pwr = 0.0f;
  s_dcs_prev_d = 0.0f;
  s_dcs_phase = 0.0f;
  s_dcs_bit_acc = 0.0f;
  s_dcs_sr = 0;
  s_dcs_bits_total = 0;
  s_dcs_cand_idx = -1;
  s_dcs_bits_since_cand = 0;
  s_dcs_confirm_cnt = 0;
  s_dcs_bits_since_lock = 0;

  s_squelch_closed_chunks = 5;
  s_logged_type = 0;
  s_logged_code = 0;
  s_logged_ctcss = 0.0f;

  if (state != NULL)
  {
    state->analog_active = 0;
    state->analog_peak = 0;
    state->analog_tone_type = 0;
    state->analog_ctcss_hz = 0.0f;
    state->analog_dcs_code = 0;
    state->analog_sample_counter = 0;
    state->aout_gainA = 2.5f;
    memset (state->analog_out, 0, sizeof (state->analog_out));
  }
}

static void
subaud_clear_locked_tone (dsd_state * state)
{
  if (state != NULL)
  {
    state->analog_tone_type = 0;
    state->analog_ctcss_hz = 0.0f;
    state->analog_dcs_code = 0;
  }
  s_logged_type = 0;
  s_logged_code = 0;
  s_logged_ctcss = 0.0f;
}

static void
subaud_ctcss_eval (dsd_opts * opts, dsd_state * state)
{
  /* If DCS is already locked on this transmission, do not overwrite it with CTCSS. */
  if (state->analog_tone_type == 2 || state->analog_tone_type == 3)
    return;

  float wbuf[CTCSS_WIN_LEN];
  float e_tot = 0.0f;
  int idx = s_ctcss_pos;
  for (int n = 0; n < CTCSS_WIN_LEN; n++)
  {
    float v = s_ctcss_ring[idx] * s_hann[n];
    wbuf[n] = v;
    e_tot += v * v;
    idx++;
    if (idx >= CTCSS_WIN_LEN)
      idx = 0;
  }

  float rms_sub = sqrtf (e_tot / (0.375f * (float)CTCSS_WIN_LEN));
  if (rms_sub < 35.0f || e_tot <= 1.0f)
  {
    s_ctcss_cand_idx = -1;
    if (state->analog_tone_type == 1)
    {
      s_ctcss_miss_cnt++;
      if (s_ctcss_miss_cnt >= 8)
      {
        subaud_clear_locked_tone (state);
        s_ctcss_miss_cnt = 0;
      }
    }
    return;
  }

  float powers[CTCSS_COUNT];
  int best_idx = -1;
  float best_p = 0.0f;

  for (int k = 0; k < CTCSS_COUNT; k++)
  {
    float coeff = s_ctcss_coeff[k];
    float s1 = 0.0f;
    float s2 = 0.0f;
    for (int n = 0; n < CTCSS_WIN_LEN; n++)
    {
      float s0 = wbuf[n] + coeff * s1 - s2;
      s2 = s1;
      s1 = s0;
    }
    float p = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    powers[k] = p;
    if (p > best_p)
    {
      best_p = p;
      best_idx = k;
    }
  }

  if (best_idx < 0)
  {
    s_ctcss_cand_idx = -1;
    if (state->analog_tone_type == 1)
    {
      s_ctcss_miss_cnt++;
      if (s_ctcss_miss_cnt >= 8)
      {
        subaud_clear_locked_tone (state);
        s_ctcss_miss_cnt = 0;
      }
    }
    return;
  }

  float adj_p = 0.0f;
  if (best_idx > 0 && powers[best_idx - 1] > adj_p)
    adj_p = powers[best_idx - 1];
  if (best_idx + 1 < CTCSS_COUNT && powers[best_idx + 1] > adj_p)
    adj_p = powers[best_idx + 1];

  float other_p = 0.0f;
  for (int k = 0; k < CTCSS_COUNT; k++)
  {
    int dk = k - best_idx;
    if (dk < 0)
      dk = -dk;
    if (dk >= 2 && powers[k] > other_p)
      other_p = powers[k];
  }

  float purity = (3.0f * best_p) / ((float)CTCSS_WIN_LEN * e_tot);
  if (purity >= 0.35f && best_p >= 3.5f * other_p && best_p >= 1.5f * adj_p)
  {
    s_ctcss_miss_cnt = 0;
    int immediate = (purity >= 0.65f && best_p >= 6.0f * other_p && best_p >= 2.5f * adj_p) ? 1 : 0;
    if (immediate || best_idx == s_ctcss_cand_idx)
    {
      state->analog_tone_type = 1;
      state->analog_ctcss_hz = k_ctcss_tones[best_idx];
      state->analog_dcs_code = 0;
      subaud_log_detection (opts, state);
    }
    s_ctcss_cand_idx = best_idx;
  }
  else
  {
    s_ctcss_cand_idx = -1;
    if (state->analog_tone_type == 1)
    {
      s_ctcss_miss_cnt++;
      if (s_ctcss_miss_cnt >= 8)
      {
        subaud_clear_locked_tone (state);
        s_ctcss_miss_cnt = 0;
      }
    }
  }
}

static int
subaud_dcs_match_word (uint32_t word, int max_err)
{
  int best_idx = -1;
  int best_err = max_err + 1;
  for (int i = 0; i < DCS_COUNT; i++)
  {
    int err = subaud_popcount23 (word ^ s_dcs_cw[i]);
    if (err < best_err)
    {
      best_err = err;
      best_idx = i;
      if (err == 0)
        break;
    }
  }
  return (best_idx >= 0 && best_err <= max_err) ? best_idx : -1;
}

static void
subaud_dcs_step (dsd_opts * opts, dsd_state * state, float x)
{
  const float phase_step = DCS_BIT_RATE / SUBAUD_FS_LOW;
  float alpha = (s_dcs_dc_cnt < 20) ? 0.10f : 0.008f;
  s_dcs_dc += alpha * (x - s_dcs_dc);
  if (s_dcs_dc_cnt < 1000)
    s_dcs_dc_cnt++;

  float d = x - s_dcs_dc;
  s_dcs_pwr = 0.98f * s_dcs_pwr + 0.02f * d * d;

  /* Zero-crossing PLL tracking bit transitions */
  if ((s_dcs_prev_d < 0.0f && d >= 0.0f) || (s_dcs_prev_d >= 0.0f && d < 0.0f))
  {
    float denom = fabsf (s_dcs_prev_d) + fabsf (d);
    if (denom > 1e-3f)
    {
      float frac = fabsf (s_dcs_prev_d) / denom;
      float edge_phase = s_dcs_phase - phase_step * (1.0f - frac);
      float err = edge_phase;
      while (err >= 0.5f)
        err -= 1.0f;
      while (err < -0.5f)
        err += 1.0f;
      s_dcs_phase -= 0.15f * err;
      if (s_dcs_phase < 0.0f)
        s_dcs_phase = 0.0f;
      if (s_dcs_phase > 1.5f)
        s_dcs_phase = 1.5f;
    }
  }
  s_dcs_prev_d = d;

  s_dcs_bit_acc += d;
  s_dcs_phase += phase_step;
  if (s_dcs_phase < 1.0f)
    return;

  s_dcs_phase -= 1.0f;
  uint32_t bit = (s_dcs_bit_acc >= 0.0f) ? 1u : 0u;
  s_dcs_bit_acc = 0.0f;
  s_dcs_sr = ((s_dcs_sr >> 1) | (bit << 22)) & 0x7FFFFFu;
  s_dcs_bits_total++;
  if (s_dcs_cand_idx >= 0)
    s_dcs_bits_since_cand++;

  if (state->analog_tone_type == 2 || state->analog_tone_type == 3)
  {
    s_dcs_bits_since_lock++;
    if (s_dcs_bits_since_lock >= 115) // ~855 ms (5 DCS words) without confirmation
    {
      subaud_clear_locked_tone (state);
      s_dcs_bits_since_lock = 0;
      s_dcs_cand_idx = -1;
      s_dcs_bits_since_cand = 0;
      s_dcs_confirm_cnt = 0;
    }
  }

  if (s_dcs_bits_total < 23 || s_dcs_pwr < (35.0f * 35.0f))
    return;

  int confirming = (s_dcs_cand_idx >= 0 && s_dcs_bits_since_cand == 23) ? 1 : 0;
  int max_err = confirming ? 1 : 0;

  int match_idx = -1;

  if (confirming)
  {
    if (subaud_popcount23 (s_dcs_sr ^ s_dcs_cw[s_dcs_cand_idx]) <= max_err)
      match_idx = s_dcs_cand_idx;
  }

  if (match_idx < 0)
    match_idx = subaud_dcs_match_word (s_dcs_sr, 0);

  if (match_idx >= 0)
  {
    if (s_dcs_cand_idx == match_idx && s_dcs_bits_since_cand == 23)
    {
      s_dcs_confirm_cnt++;
      s_dcs_bits_since_cand = 0;
      if (s_dcs_confirm_cnt >= 1)
      {
        s_dcs_bits_since_lock = 0;
        s_ctcss_miss_cnt = 0;
        state->analog_tone_type = 2;
        state->analog_dcs_code = (int)k_dcs_codes[match_idx];
        state->analog_ctcss_hz = 0.0f;
        subaud_log_detection (opts, state);
      }
    }
    else if (s_dcs_cand_idx < 0 || s_dcs_bits_since_cand > 23)
    {
      s_dcs_cand_idx = match_idx;
      s_dcs_bits_since_cand = 0;
      s_dcs_confirm_cnt = 0;
    }
  }
  else if (s_dcs_cand_idx >= 0 && s_dcs_bits_since_cand >= 46)
  {
    s_dcs_cand_idx = -1;
    s_dcs_bits_since_cand = 0;
    s_dcs_confirm_cnt = 0;
  }
}

void
analog_subaudible_process (dsd_opts * opts, dsd_state * state, const short * samples_48k, int len, int squelch_open)
{
  if (state == NULL || samples_48k == NULL || len <= 0)
    return;

  subaud_init_tables();

  if (!squelch_open)
  {
    s_prev_squelch_open = 0;
    if (s_squelch_closed_chunks < 5)
    {
      s_squelch_closed_chunks++;
      if (s_squelch_closed_chunks >= 5)
      {
#ifdef USE_RTLSDR
        int was_active = (state->analog_active == 1);
#endif
        analog_subaudible_reset (state);
#ifdef USE_RTLSDR
        if (was_active && opts != NULL && opts->analog_only == 1 && opts->audio_in_type == 3)
          rtl_reset_afc();
#endif
      }
    }
    return;
  }

  s_squelch_closed_chunks = 0;
  state->analog_active = 1;
  if (!s_prev_squelch_open)
  {
    subaud_reset_voice_filters();
    s_prev_squelch_open = 1;
  }

  int chunk_peak = 0;
  for (int i = 0; i < len; i++)
  {
    int s = (int)samples_48k[i];
    int a = (s < 0) ? -s : s;
    if (a > chunk_peak)
      chunk_peak = a;

    s_decim1_acc += (float)s;
    s_decim1_cnt++;
    if (s_decim1_cnt >= SUBAUD_DECIM1)
    {
      float x = s_decim1_acc * 0.1f;
      s_decim1_acc = 0.0f;
      s_decim1_cnt = 0;

      x = (float)subaud_biquad_step (&s_lpf[0], (double)x);
      x = (float)subaud_biquad_step (&s_lpf[1], (double)x);
      x = (float)subaud_biquad_step (&s_lpf[2], (double)x);

      s_decim2_cnt++;
      if (s_decim2_cnt >= SUBAUD_DECIM2)
      {
        s_decim2_cnt = 0;

        /* CTCSS branch: 1st-order ~20 Hz HPF + Goertzel bank */
        float y = 0.85f * (s_ctcss_hpf_y + x - s_ctcss_hpf_x);
        s_ctcss_hpf_x = x;
        s_ctcss_hpf_y = y;

        s_ctcss_ring[s_ctcss_pos] = y;
        s_ctcss_pos++;
        if (s_ctcss_pos >= CTCSS_WIN_LEN)
          s_ctcss_pos = 0;
        if (s_ctcss_filled < CTCSS_WIN_LEN)
          s_ctcss_filled++;
        s_ctcss_hop++;
        if (s_ctcss_filled >= CTCSS_WIN_LEN && s_ctcss_hop >= CTCSS_HOP_LEN)
        {
          s_ctcss_hop = 0;
          subaud_ctcss_eval (opts, state);
        }

        /* DCS branch: adaptive DC tracker + zero-crossing PLL + Golay(23,12) */
        subaud_dcs_step (opts, state, x);
      }
    }
  }

  state->analog_peak = (state->analog_peak * 2 + chunk_peak) / 3;
}

void
analog_voice_filter (const dsd_opts * opts, const dsd_state * state, short * samples_48k, int len)
{
  if (opts == NULL || samples_48k == NULL || len <= 0)
    return;

  subaud_init_tables();

  int do_hpf = (opts->use_hpf == 1);
  int do_deemph = (opts->use_pbf == 1);
  int do_lpf = (opts->use_lpf == 1);

  int do_notch = (do_hpf && state != NULL && state->analog_tone_type == 1 &&
                  state->analog_ctcss_hz >= 60.0f && state->analog_ctcss_hz <= 265.0f);
  if (do_notch)
  {
    if (fabsf (state->analog_ctcss_hz - s_notch_hz) > 0.05f)
    {
      subaud_biquad_init_notch (&s_ctcss_notch, (double)state->analog_ctcss_hz, SUBAUD_FS_IN, 10.0);
      s_notch_hz = state->analog_ctcss_hz;
      s_notch_mix = (s_fade_in_pos == 0) ? 1.0 : 0.0;
    }
  }
  else if (s_notch_hz != 0.0f)
  {
    s_notch_hz = 0.0f;
    s_ctcss_notch.z1 = 0.0;
    s_ctcss_notch.z2 = 0.0;
    s_notch_mix = 0.0;
  }

  for (int i = 0; i < len; i++)
  {
    double x = (double)samples_48k[i];

    /* Always-on 25 Hz 1st-order DC blocker */
    double dc_y = s_dc_b * (x - s_dc_x1) + s_dc_a * s_dc_y1;
    s_dc_x1 = x;
    s_dc_y1 = dc_y;
    x = dc_y;

    if (do_hpf)
    {
      x = subaud_biquad_step (&s_voice_hpf[0], x);
      x = subaud_biquad_step (&s_voice_hpf[1], x);
      if (do_notch)
      {
        double ny = subaud_biquad_step (&s_ctcss_notch, x);
        if (s_notch_mix < 1.0)
        {
          x = x + s_notch_mix * (ny - x);
          s_notch_mix += 1.0 / (double)VOICE_FADE_IN_SAMPLES;
          if (s_notch_mix > 1.0)
            s_notch_mix = 1.0;
        }
        else
        {
          x = ny;
        }
      }
    }
    if (do_deemph)
    {
      double y = s_deemph_b0 * (x + s_deemph_x1) - s_deemph_a1 * s_deemph_y1;
      s_deemph_x1 = x;
      s_deemph_y1 = y;
      x = y;
    }
    if (do_lpf)
    {
      x = subaud_biquad_step (&s_voice_lpf[0], x);
      x = subaud_biquad_step (&s_voice_lpf[1], x);
    }
    if (s_fade_in_pos < VOICE_FADE_IN_SAMPLES)
    {
      double w = 0.5 * (1.0 - cos (M_PI * (double)s_fade_in_pos / (double)VOICE_FADE_IN_SAMPLES));
      x *= w;
      s_fade_in_pos++;
    }
    if (x > 32767.0)
      x = 32767.0;
    else if (x < -32768.0)
      x = -32768.0;
    samples_48k[i] = (short)x;
  }
}
