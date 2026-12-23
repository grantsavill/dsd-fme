/*-------------------------------------------------------------------------------
 * dmr_lcn_finder.c
 * DMR LCN / LSN Finder for DMR Tier III / Capacity Max, Motorola Capacity Plus, and Hytera XPT
 *-----------------------------------------------------------------------------*/

#include "dsd.h"

#define LF_MAX_FREQS         64
#define LF_MAX_GRANTS        16

#define LF_SETTLE_RTL_MS         150
#define LF_SETTLE_RIGCTL_MS      450
#define LF_HUNT_FAST_MS          1200
#define LF_HUNT_DMR_EXT_MS       2200
#define LF_HUNT_SLOW_MS          5000
#define LF_PROBE_DEAD_MS         700
#define LF_PROBE_DEAD_RIGCTL_MS  950
#define LF_PROBE_ACTIVE_MS       1800
#define LF_PROBE_ACTIVE_RIGCTL_MS 2200
#define LF_PROBE_CC_LPCN_MS      2800
#define LF_PROBE_CC_LPCN_IDLE_MS 2200
#define LF_PROBE_CC_LPCN_MAX_MS  25000
#define LF_CC_LPCN_COOLDOWN_MS   6000
#define LF_T3_COMP_WAIT_MS       600
#define LF_GRANT_TTL_MS          6500
#define LF_CAP_GRANT_TTL_MS      2200
#define LF_XPT_GRANT_TTL_MS      3500
#define LF_CAP_BEACON_GAP_MS     1000
#define LF_CAP_HUNT_REST_MS      6500
#define LF_CAP_HUNT_BEACON_WAIT_MS 11000
#define LF_CAP_CONT_REST_MS      8000
#define LF_CAP_VOICE_IDLE_CLEAR_MS 6000
#define LF_CAP_BOTH_VOICE_MS     1500
#define LF_CONFIRM_MIN_SPAN_MS   100
#define LF_T3_CC_LOST_MS         4500
#define LF_CAP_REST_LOST_MS      6500
#define LF_CAP_REST_LOST_COOLDOWN_MS 30000

typedef enum {
  LF_SYS_UNKNOWN = 0,
  LF_SYS_T3 = 1,
  LF_SYS_CAP_PLUS = 2,
  LF_SYS_XPT = 3
} lf_sys_type_t;

typedef enum {
  LF_STATE_IDLE = 0,
  LF_STATE_HUNTING,
  LF_STATE_T3_CAMP_CC,
  LF_STATE_T3_WAIT_COMP,
  LF_STATE_T3_PROBING,
  LF_STATE_T3_PROBE_CC_LPCN,
  LF_STATE_CAP_HUNT_REST,
  LF_STATE_CAP_CAMP_REST,
  LF_STATE_CAP_PROBING,
  LF_STATE_COMPLETE
} lf_state_t;

typedef struct {
  long int freq;
  int      known_ch;         /* 0 = unmapped, else LPCN or odd Cap+ LSN1 */
  int      known_ch2;        /* 0 or LSN2 = known_ch + 1 for Cap+ pair */
  uint8_t  is_cap_plus_pair;
  uint8_t  is_cc;            /* Tier III current CC or Cap+ Rest marker */
  uint8_t  from_csv;
  uint8_t  has_col3;
  char     col3[64];
  int      color_code;       /* -1 if none/wildcard, 0..63 if numeric CC/RAN */
  int      pending_ch;
  int      pending_hits;
  long long last_probe_ms;
  long long last_visit_ms;
  uint8_t  last_visit_kind; /* 0=quiet, 1=saw DMR, 2=non-DMR RF carrier */
} lf_entry_t;

typedef struct {
  uint16_t  chan;            /* T3 LPCN or Cap+ LSN (1..16) */
  uint8_t   slot;            /* 0 or 1 */
  uint32_t  tg;
  uint32_t  src;
  uint8_t   is_group;
  uint8_t   is_10bit_tg;
  uint8_t   is_cap_plus;
  uint8_t   is_xpt;
  uint8_t   is_xpt_hash;
  long long ts_ms;
} lf_grant_t;

typedef struct {
  lf_entry_t    entries[LF_MAX_FREQS];
  int           entry_count;
  char          csv_header[256];
  uint8_t       has_csv_header;

  lf_sys_type_t sys_type;
  lf_state_t    state;

  long int      cur_tuned_freq;
  long long     tune_time_ms;
  long long     comp_wait_start_ms;
  long long     last_dmr_sync_ms;
  uint8_t       dmr_seen_on_freq;

  uint16_t      t3_syscode;
  uint16_t      probe_syscode;
  long int      t3_cc_freq;
  long long     t3_cc_lpcn_last_try_ms;

  int           cap_cur_rest_lsn;
  long int      cap_rest_freq;
  long int      cap_rest_lost_freq;
  long long     cap_rest_lost_ms;
  long long     cap_slot_voice_ms[2];
  uint8_t       cap_status_seen_slot[2];
  uint8_t       cap_last_busy[16];
  long long     cap_last_status_on_freq_ms;
  int           cap_idle_rest_lsn;
  int           cap_idle_rest_bursts;
  int           cap_idle_rest_frames;
  long long     cap_idle_rest_first_ms;
  long long     cap_idle_rest_last_ms;

  int           xpt_cur_free_lcn;
  uint8_t       xpt_sig_on_freq;       /* XPT CSBK 0x0A/0x0B, SLCO 0x08, or FLCO 0x09 seen on cur freq */
  uint8_t       xpt_foreign_on_freq;   /* non-XPT TIII/Cap+ signature seen on cur freq */
  uint8_t       xpt_lsn_null[16];      /* ST-3 tg==0 (Null/uninstalled) reported per LSN on cur freq */
  long long     xpt_bank_ts_ms[3];     /* last CSBK 0x0A bank update timestamp for SN 0, 1, 2 */
  long int      xpt_probe_return_freq; /* fallback freq after probing when Free LCN freq is unmapped */

  lf_grant_t    grants[LF_MAX_GRANTS];

  int           hunt_idx;
  int           hunt_pass;
  int           cap_hunt_unmapped_left;
  int           probe_idx;
  int           probe_start_idx;
  int           probe_checked;
  uint8_t       probe_tried[LF_MAX_FREQS];
  uint8_t       complete_logged;
  uint8_t       dirty_csv;
  uint8_t       tuned_since_tick;
  int           probe_match_ch;
  int           probe_match_hits;
  long long     probe_match_first_ms;
  uint16_t      pclear_pending_lpcn;
  int           pclear_pending_hits;
  char          status_text[96];
} dmr_lcn_finder_ctx_t;

static dmr_lcn_finder_ctx_t g_lf;

static long long lf_now_ms (void)
{
  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
    return ((long long)ts.tv_sec * 1000LL) + ((long long)ts.tv_nsec / 1000000LL);
  return (long long)time(NULL) * 1000LL;
}

static long long lf_settle_ms (dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return LF_SETTLE_RTL_MS;
  return LF_SETTLE_RIGCTL_MS;
}

static long long lf_probe_dead_ms (dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return LF_PROBE_DEAD_MS;
  return LF_PROBE_DEAD_RIGCTL_MS;
}

static long long lf_probe_active_ms (dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return LF_PROBE_ACTIVE_MS;
  return LF_PROBE_ACTIVE_RIGCTL_MS;
}

static int lf_is_settled (dsd_opts * opts, long long now_ms)
{
  if (g_lf.tune_time_ms == 0)
    return 1;
  return ((now_ms - g_lf.tune_time_ms) >= lf_settle_ms(opts));
}

static int lf_freq_match (long int a, long int b)
{
  if (a <= 0 || b <= 0)
    return 0;
  return (labs(a - b) <= 500L);
}

static int lf_find_entry_by_freq (long int freq)
{
  if (freq <= 0)
    return -1;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (lf_freq_match(g_lf.entries[i].freq, freq))
      return i;
  }
  return -1;
}

static int lf_count_mapped (int exclude_cc)
{
  int cnt = 0;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (exclude_cc && g_lf.entries[i].is_cc)
      continue;
    if (g_lf.entries[i].known_ch > 0)
      cnt++;
  }
  return cnt;
}

static int lf_count_unmapped (int exclude_cc)
{
  int cnt = 0;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (exclude_cc && g_lf.entries[i].is_cc)
      continue;
    if (g_lf.entries[i].known_ch == 0)
      cnt++;
  }
  return cnt;
}

static uint8_t lf_xpt_priv_hash (uint32_t target)
{
  uint8_t bits[16];
  uint16_t t16 = (uint16_t)(target & 0xFFFFU);
  for (int i = 0; i < 16; i++)
    bits[i] = (uint8_t)((t16 >> (15 - i)) & 1U);
  return crc8(bits, 16);
}

static void lf_expire_grants (long long now_ms)
{
  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].chan == 0)
      continue;
    long long ttl = g_lf.grants[i].is_xpt ? LF_XPT_GRANT_TTL_MS :
                    (g_lf.grants[i].is_cap_plus ? LF_CAP_GRANT_TTL_MS : LF_GRANT_TTL_MS);
    if ((now_ms - g_lf.grants[i].ts_ms) > ttl)
      memset(&g_lf.grants[i], 0, sizeof(g_lf.grants[i]));
  }
}

static void lf_clear_grants (void)
{
  memset(g_lf.grants, 0, sizeof(g_lf.grants));
}

static void lf_sync_entries_from_state (dsd_state * state)
{
  if (state == NULL)
    return;
  if (g_lf.entry_count == 0 && state->lcn_freq_count > 0)
  {
    for (int i = 0; i < state->lcn_freq_count && i < 50; i++)
    {
      long int f = state->trunk_lcn_freq[i];
      if (f <= 0 || lf_find_entry_by_freq(f) >= 0)
        continue;
      dmr_lcn_finder_register_csv_row(0, f, -1, "");
    }
  }
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    lf_entry_t * e = &g_lf.entries[i];
    if (e->known_ch == 0)
    {
      for (int ch = 1; ch < 0xFFFF; ch++)
      {
        if (lf_freq_match(state->trunk_chan_map[ch], e->freq))
        {
          e->known_ch = ch;
          g_lf.dirty_csv = 1;
          if (ch <= 31 && (ch & 1) == 1 && lf_freq_match(state->trunk_chan_map[ch + 1], e->freq))
          {
            e->known_ch2 = ch + 1;
            e->is_cap_plus_pair = 1;
          }
          break;
        }
      }
    }
  }
}

static int lf_can_tune (const dsd_opts * opts)
{
  if (opts == NULL)
    return 0;
  if (opts->use_rigctl == 1 && opts->rigctl_sockfd != 0)
    return 1;
  if (opts->audio_in_type == 3)
    return 1;
  return 0;
}

static int lf_freq_is_oor (const dsd_opts * opts, long int freq)
{
#ifdef USE_RTLSDR
  if (opts != NULL && opts->audio_in_type == 3 && opts->spyserver_enabled == 1 &&
      freq > 0 && spyserver_get_error(NULL, 0, NULL, NULL) == 0)
    return spyserver_freq_out_of_range((uint32_t)freq, NULL, NULL);
#else
  UNUSED(opts); UNUSED(freq);
#endif
  return 0;
}

static int lf_fft_freq_snr_db (const dsd_opts * opts, long int freq)
{
  if (lf_freq_is_oor(opts, freq))
    return -1;
#ifdef USE_RTLSDR
  if (opts != NULL && opts->audio_in_type == 3 && opts->spyserver_enabled == 1 && freq > 0)
    return spyserver_get_fast_freq_snr_db((uint32_t)freq);
#else
  UNUSED(opts); UNUSED(freq);
#endif
  return -1;
}

static int lf_fft_disp_snr_db (const dsd_opts * opts, long int freq)
{
  if (lf_freq_is_oor(opts, freq))
    return -1;
#ifdef USE_RTLSDR
  if (opts != NULL && opts->audio_in_type == 3 && opts->spyserver_enabled == 1 && freq > 0)
    return spyserver_get_freq_snr_db((uint32_t)freq);
#else
  UNUSED(opts); UNUSED(freq);
#endif
  return -1;
}

static int lf_fft_cooldown_ok (const lf_entry_t * e, long long now_ms)
{
  if (e->last_visit_ms == 0)
    return 1;
  long long cd = (e->last_visit_kind == 2) ? 30000 : ((e->last_visit_kind == 1) ? 8000 : 2000);
  return ((now_ms - e->last_visit_ms) >= cd) ? 1 : 0;
}

static int lf_tune (dsd_opts * opts, dsd_state * state, long int target_freq)
{
  if (opts == NULL || state == NULL || target_freq <= 0)
    return 0;

  long int cur_f = trunk_get_current_freq(opts, state);
  if (lf_freq_match(cur_f, target_freq) && lf_freq_match(g_lf.cur_tuned_freq, target_freq))
    return 0;

  dmr_reset_blocks(opts, state);
  if (g_lf.sys_type == LF_SYS_UNKNOWN)
  {
    dmr_active_channel_clear(state);
    dmr_known_channels_clear(state);
  }
  state->lastsrc = 0;
  state->lasttg = 0;
  state->lastsrcR = 0;
  state->lasttgR = 0;
  state->dmr_bcast_tg[0] = 0;
  state->dmr_bcast_tg[1] = 0;
  state->dmr_hangtime[0] = 0;
  state->dmr_hangtime[1] = 0;
  state->dmr_so = 0;
  state->dmr_soR = 0;
  state->dmr_fid = 0;
  state->dmr_fidR = 0;
  state->payload_algid = 0;
  state->payload_algidR = 0;
  state->payload_keyid = 0;
  state->payload_keyidR = 0;
  state->payload_mi = 0;
  state->payload_miR = 0;
  state->payload_miP = 0;
  state->payload_miN = 0;
  state->gi[0] = -1;
  state->gi[1] = -1;
  state->dmrburstL = 17;
  state->dmrburstR = 17;
  state->color_code_ok = 0;
  state->dmr_color_code = 16;
  state->dmr_dm_ts = 0;
  state->dmr_unconfirmed_sync = 0;
  state->dmr_cach_counter = 0;
  memset(state->dmr_cach_fragment, 1, sizeof(state->dmr_cach_fragment));
  dmr_talker_alias_reset(state, 0);
  dmr_talker_alias_reset(state, 1);
  sprintf(state->call_string[0], "%s", "                     ");
  sprintf(state->call_string[1], "%s", "                     ");
  ambe_hw_reset_call(0);
  ambe_hw_reset_call(1);
  opts->p25_is_tuned = 0;
  state->p25_vc_freq[0] = 0;
  state->p25_vc_freq[1] = 0;

  if (opts->use_rigctl == 1 && opts->rigctl_sockfd != 0)
  {
    if (opts->setmod_bw != 0)
      SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
    SetFreq(opts->rigctl_sockfd, target_freq);
  }
  else if (opts->audio_in_type == 3)
  {
    #ifdef USE_RTLSDR
    if (opts->rtl_started == 1)
      rtl_dev_tune(opts, target_freq);
    else
      opts->rtlsdr_center_freq = (uint32_t)target_freq;
    #endif
  }

  int prev_idx = lf_find_entry_by_freq(g_lf.cur_tuned_freq);
  if (prev_idx >= 0)
  {
    if (g_lf.dmr_seen_on_freq)
      g_lf.entries[prev_idx].last_visit_kind = 1;
    else if (lf_fft_freq_snr_db(opts, g_lf.cur_tuned_freq) >= 7)
      g_lf.entries[prev_idx].last_visit_kind = 2;
    else
      g_lf.entries[prev_idx].last_visit_kind = 0;
  }
  g_lf.cur_tuned_freq = target_freq;
  g_lf.tune_time_ms = lf_now_ms();
  int tuned_idx = lf_find_entry_by_freq(target_freq);
  if (tuned_idx >= 0)
  {
    g_lf.entries[tuned_idx].last_visit_ms = g_lf.tune_time_ms;
    g_lf.entries[tuned_idx].last_visit_kind = 0;
  }
  g_lf.last_dmr_sync_ms = g_lf.tune_time_ms;
  g_lf.tuned_since_tick = 1;
  g_lf.dmr_seen_on_freq = 0;
  g_lf.probe_syscode = 0;
  g_lf.probe_match_ch = 0;
  g_lf.probe_match_hits = 0;
  g_lf.probe_match_first_ms = 0;
  g_lf.pclear_pending_lpcn = 0;
  g_lf.pclear_pending_hits = 0;
  g_lf.cap_slot_voice_ms[0] = 0;
  g_lf.cap_slot_voice_ms[1] = 0;
  g_lf.cap_status_seen_slot[0] = 0;
  g_lf.cap_status_seen_slot[1] = 0;
  memset(g_lf.cap_last_busy, 0, sizeof(g_lf.cap_last_busy));
  g_lf.cap_last_status_on_freq_ms = 0;
  g_lf.cap_idle_rest_lsn = 0;
  g_lf.cap_idle_rest_bursts = 0;
  g_lf.cap_idle_rest_frames = 0;
  g_lf.cap_idle_rest_first_ms = 0;
  g_lf.cap_idle_rest_last_ms = 0;
  g_lf.xpt_sig_on_freq = 0;
  g_lf.xpt_foreign_on_freq = 0;
  memset(g_lf.xpt_lsn_null, 0, sizeof(g_lf.xpt_lsn_null));
  memset(g_lf.xpt_bank_ts_ms, 0, sizeof(g_lf.xpt_bank_ts_ms));
  state->last_cc_sync_time = time(NULL);
  return 1;
}

static void lf_sync_external_freq (dsd_opts * opts, dsd_state * state, long long now_ms)
{
  if (opts == NULL || state == NULL)
    return;
  if (g_lf.state != LF_STATE_COMPLETE &&
      !(g_lf.sys_type == LF_SYS_T3 && g_lf.t3_cc_freq != 0 &&
        g_lf.state == LF_STATE_T3_CAMP_CC && lf_count_unmapped(1) == 0))
    return;

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0 || lf_freq_match(cur_f, g_lf.cur_tuned_freq))
    return;

  g_lf.cur_tuned_freq = cur_f;
  g_lf.tune_time_ms = now_ms;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.probe_syscode = 0;
  g_lf.cap_slot_voice_ms[0] = 0;
  g_lf.cap_slot_voice_ms[1] = 0;
  g_lf.cap_status_seen_slot[0] = 0;
  g_lf.cap_status_seen_slot[1] = 0;
  g_lf.cap_last_status_on_freq_ms = 0;
  g_lf.cap_idle_rest_lsn = 0;
  g_lf.cap_idle_rest_bursts = 0;
  g_lf.cap_idle_rest_frames = 0;
  g_lf.cap_idle_rest_first_ms = 0;
  g_lf.cap_idle_rest_last_ms = 0;
  g_lf.xpt_sig_on_freq = 0;
  g_lf.xpt_foreign_on_freq = 0;
  memset(g_lf.xpt_lsn_null, 0, sizeof(g_lf.xpt_lsn_null));
  memset(g_lf.xpt_bank_ts_ms, 0, sizeof(g_lf.xpt_bank_ts_ms));
}

static int lf_csv_entry_before (const lf_entry_t * a, const lf_entry_t * b)
{
  int a_mapped = (a->known_ch > 0) ? 1 : 0;
  int b_mapped = (b->known_ch > 0) ? 1 : 0;
  if (a_mapped != b_mapped)
    return a_mapped > b_mapped;
  if (a_mapped && a->known_ch != b->known_ch)
    return a->known_ch < b->known_ch;
  return a->freq < b->freq;
}

static void lf_save_csv (dsd_opts * opts)
{
  if (opts == NULL || opts->chan_in_file[0] == '\0' || g_lf.entry_count <= 0)
    return;

  char tmp_path[1040];
  snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", opts->chan_in_file);

  FILE * fp = fopen(tmp_path, "w");
  int used_tmp = (fp != NULL);
  if (fp == NULL)
    fp = fopen(opts->chan_in_file, "w");
  if (fp == NULL)
  {
    fprintf(stderr, "\n LCN Finder: Failed to open '%s' for saving.\n", opts->chan_in_file);
    return;
  }

  const char * hdr = g_lf.csv_header;
  if (!g_lf.has_csv_header || hdr[0] == '\0')
  {
    hdr = (g_lf.sys_type == LF_SYS_CAP_PLUS) ? "LSN(dec),frequency(Hz)" :
          (g_lf.sys_type == LF_SYS_XPT) ? "LCN(dec),frequency(Hz)" :
          "ChannelNumber(dec),frequency(Hz)";
  }
  fprintf(fp, "%s\n", hdr);

  int order[LF_MAX_FREQS];
  int n = g_lf.entry_count;
  if (n > LF_MAX_FREQS)
    n = LF_MAX_FREQS;
  for (int i = 0; i < n; i++)
    order[i] = i;
  for (int i = 1; i < n; i++)
  {
    int idx = order[i];
    int j = i - 1;
    while (j >= 0 && lf_csv_entry_before(&g_lf.entries[idx], &g_lf.entries[order[j]]))
    {
      order[j + 1] = order[j];
      j--;
    }
    order[j + 1] = idx;
  }

  for (int i = 0; i < n; i++)
  {
    lf_entry_t * e = &g_lf.entries[order[i]];
    if (e->is_cap_plus_pair && e->known_ch > 0 && e->known_ch2 == e->known_ch + 1)
    {
      if (e->has_col3 && e->col3[0] != '\0')
      {
        fprintf(fp, "%d,%ld,%s\n", e->known_ch, e->freq, e->col3);
        fprintf(fp, "%d,%ld,%s\n", e->known_ch2, e->freq, e->col3);
      }
      else
      {
        fprintf(fp, "%d,%ld\n", e->known_ch, e->freq);
        fprintf(fp, "%d,%ld\n", e->known_ch2, e->freq);
      }
    }
    else if (e->known_ch > 0)
    {
      if (e->has_col3 && e->col3[0] != '\0')
        fprintf(fp, "%d,%ld,%s\n", e->known_ch, e->freq, e->col3);
      else
        fprintf(fp, "%d,%ld\n", e->known_ch, e->freq);
    }
    else
    {
      if (e->has_col3 && e->col3[0] != '\0')
        fprintf(fp, "0,%ld,%s\n", e->freq, e->col3);
      else
        fprintf(fp, "0,%ld\n", e->freq);
    }
  }

  fclose(fp);
  if (used_tmp)
  {
    if (rename(tmp_path, opts->chan_in_file) != 0)
    {
      remove(opts->chan_in_file);
      if (rename(tmp_path, opts->chan_in_file) != 0)
      {
        FILE * dst = fopen(opts->chan_in_file, "w");
        FILE * src = fopen(tmp_path, "r");
        if (dst != NULL && src != NULL)
        {
          char buf[512];
          size_t n;
          while ((n = fread(buf, 1, sizeof(buf), src)) > 0)
            fwrite(buf, 1, n, dst);
        }
        if (src != NULL) fclose(src);
        if (dst != NULL) fclose(dst);
        remove(tmp_path);
      }
    }
  }
}

static void lf_update_status_text (void)
{
  int total = g_lf.entry_count;
  if (total == 0)
  {
    snprintf(g_lf.status_text, sizeof(g_lf.status_text), "No frequencies loaded (-C)");
    return;
  }
  switch (g_lf.state)
  {
    case LF_STATE_IDLE:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text), "Idle");
      break;
    case LF_STATE_HUNTING:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               "Scanning %.6f MHz...", (double)g_lf.cur_tuned_freq / 1000000.0);
      break;
    case LF_STATE_T3_CAMP_CC:
      if (g_lf.sys_type == LF_SYS_T3 && g_lf.t3_cc_freq != 0 && lf_count_unmapped(1) == 0)
        snprintf(g_lf.status_text, sizeof(g_lf.status_text), "Trunking (waiting CC LPCN)...");
      else
        snprintf(g_lf.status_text, sizeof(g_lf.status_text),
                 "Waiting on CC %.6f MHz...", (double)g_lf.t3_cc_freq / 1000000.0);
      break;
    case LF_STATE_T3_WAIT_COMP:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               "Checking composite CC %.6f MHz...", (double)g_lf.t3_cc_freq / 1000000.0);
      break;
    case LF_STATE_T3_PROBING:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               "Probing %.6f MHz...", (double)g_lf.cur_tuned_freq / 1000000.0);
      break;
    case LF_STATE_T3_PROBE_CC_LPCN:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               "Checking VC %.6f MHz for CC LPCN...", (double)g_lf.cur_tuned_freq / 1000000.0);
      break;
    case LF_STATE_CAP_HUNT_REST:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               (g_lf.sys_type == LF_SYS_XPT) ? "Hunting Free %.6f MHz..." : "Hunting Rest %.6f MHz...",
               (double)g_lf.cur_tuned_freq / 1000000.0);
      break;
    case LF_STATE_CAP_CAMP_REST:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               (g_lf.sys_type == LF_SYS_XPT) ? "Monitoring Free %.6f MHz..." : "Monitoring Rest %.6f MHz...",
               (double)g_lf.cap_rest_freq / 1000000.0);
      break;
    case LF_STATE_CAP_PROBING:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text),
               "Probing %.6f MHz...", (double)g_lf.cur_tuned_freq / 1000000.0);
      break;
    case LF_STATE_COMPLETE:
      snprintf(g_lf.status_text, sizeof(g_lf.status_text), "Complete");
      break;
  }
}

static void lf_check_completion (dsd_opts * opts, dsd_state * state)
{
  if (g_lf.entry_count <= 0)
    return;
  if (lf_count_unmapped(0) == 0)
  {
    int was_complete = (g_lf.state == LF_STATE_COMPLETE);
    int was_blocking = dmr_lcn_finder_blocks_trunking(opts);
    g_lf.state = LF_STATE_COMPLETE;
    if (!g_lf.complete_logged)
    {
      g_lf.complete_logged = 1;
      fprintf(stderr, "\n%s [LCN FINDER] Complete: all %d frequencies mapped to %s!%s\n",
              KGRN, g_lf.entry_count,
              (opts->chan_in_file[0] != '\0') ? opts->chan_in_file : "memory", KNRM);
    }
    if (!was_complete && was_blocking)
    {
      if (state != NULL && state->event_history_s != NULL)
      {
        init_event_history(&state->event_history_s[0], 0, 1);
        init_event_history(&state->event_history_s[1], 0, 1);
      }
      if (g_lf.sys_type == LF_SYS_T3 && g_lf.t3_cc_freq != 0)
      {
        state->p25_cc_freq = g_lf.t3_cc_freq;
        opts->p25_is_tuned = 0;
        lf_tune(opts, state, g_lf.t3_cc_freq);
      }
      else if ((g_lf.sys_type == LF_SYS_CAP_PLUS || g_lf.sys_type == LF_SYS_XPT) && g_lf.cap_rest_freq != 0)
      {
        state->p25_cc_freq = g_lf.cap_rest_freq;
        opts->p25_is_tuned = 0;
        lf_tune(opts, state, g_lf.cap_rest_freq);
      }
    }
    lf_update_status_text();
  }
}

static int lf_confirm_t3 (dsd_opts * opts, dsd_state * state, int idx, uint16_t lpcn, const char * reason, int allow_overwrite)
{
  if (opts == NULL || state == NULL || idx < 0 || idx >= g_lf.entry_count)
    return 0;
  if (lpcn == 0 || lpcn >= 0xFFF)
    return 0;

  lf_entry_t * e = &g_lf.entries[idx];
  if (e->known_ch == (int)lpcn)
  {
    state->trunk_chan_map[lpcn] = e->freq;
    if (e->is_cc || lf_freq_match(e->freq, g_lf.t3_cc_freq))
    {
      e->is_cc = 1;
      trunk_set_t3_cc_lpcn((int)lpcn);
    }
    return 0;
  }

  if (!allow_overwrite)
  {
    if (state->trunk_chan_map[lpcn] != 0 && !lf_freq_match(state->trunk_chan_map[lpcn], e->freq))
      return 0;
    if (e->known_ch != 0)
      return 0;
  }

  int old_ch = e->known_ch;
  int left_complete = 0;
  if (allow_overwrite)
  {
    if (old_ch > 0 && old_ch < 0xFFFF && lf_freq_match(state->trunk_chan_map[old_ch], e->freq))
      state->trunk_chan_map[old_ch] = 0;
    if (e->is_cap_plus_pair && e->known_ch2 > 0 && e->known_ch2 < 0xFFFF &&
        lf_freq_match(state->trunk_chan_map[e->known_ch2], e->freq))
      state->trunk_chan_map[e->known_ch2] = 0;

    for (int j = 0; j < g_lf.entry_count; j++)
    {
      if (j == idx)
        continue;
      lf_entry_t * o = &g_lf.entries[j];
      if (o->known_ch == (int)lpcn ||
          (o->is_cap_plus_pair && o->known_ch2 == (int)lpcn) ||
          (state->trunk_chan_map[lpcn] != 0 && lf_freq_match(state->trunk_chan_map[lpcn], o->freq)))
      {
        if (o->known_ch > 0 && o->known_ch < 0xFFFF && lf_freq_match(state->trunk_chan_map[o->known_ch], o->freq))
          state->trunk_chan_map[o->known_ch] = 0;
        if (o->is_cap_plus_pair && o->known_ch2 > 0 && o->known_ch2 < 0xFFFF &&
            lf_freq_match(state->trunk_chan_map[o->known_ch2], o->freq))
          state->trunk_chan_map[o->known_ch2] = 0;
        if (lf_freq_match(state->trunk_chan_map[lpcn], o->freq))
          state->trunk_chan_map[lpcn] = 0;
        o->known_ch = 0;
        o->known_ch2 = 0;
        o->is_cap_plus_pair = 0;
        o->pending_ch = 0;
        o->pending_hits = 0;
        dmr_cc_scan_sync_csv_chan(o->freq, 0, 0, 0);
        if (g_lf.state == LF_STATE_COMPLETE)
        {
          g_lf.state = LF_STATE_T3_CAMP_CC;
          g_lf.complete_logged = 0;
          left_complete = 1;
        }
      }
    }
  }

  e->known_ch = (int)lpcn;
  e->known_ch2 = 0;
  e->is_cap_plus_pair = 0;
  e->pending_ch = 0;
  e->pending_hits = 0;
  dmr_cc_scan_sync_csv_chan(e->freq, e->known_ch, 0, 0);

  state->trunk_chan_map[lpcn] = e->freq;
  if (e->has_col3 && e->color_code >= 0)
    trunk_set_chan_access_code(lpcn, e->color_code);
  if (e->is_cc || lf_freq_match(e->freq, g_lf.t3_cc_freq))
  {
    e->is_cc = 1;
    trunk_set_t3_cc_lpcn((int)lpcn);
  }

  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].chan == lpcn)
      memset(&g_lf.grants[i], 0, sizeof(g_lf.grants[i]));
  }

  if (old_ch > 0)
  {
    fprintf(stderr, "\n%s [LCN FINDER] Updated LPCN %d -> %u for %.6f MHz (%s)%s\n",
            KGRN, old_ch, (unsigned)lpcn, (double)e->freq / 1000000.0,
            reason ? reason : "match", KNRM);
  }
  else
  {
    fprintf(stderr, "\n%s [LCN FINDER] Confirmed LPCN %u -> %.6f MHz (%s)%s\n",
            KGRN, (unsigned)lpcn, (double)e->freq / 1000000.0,
            reason ? reason : "match", KNRM);
  }

  g_lf.dirty_csv = 1;
  lf_save_csv(opts);
  lf_check_completion(opts, state);
  if (left_complete && g_lf.state == LF_STATE_T3_CAMP_CC && g_lf.t3_cc_freq != 0 &&
      dmr_lcn_finder_blocks_trunking(opts))
  {
    state->p25_cc_freq = g_lf.t3_cc_freq;
    lf_tune(opts, state, g_lf.t3_cc_freq);
  }
  lf_update_status_text();
  return 1;
}

static int lf_confirm_cap_plus (dsd_opts * opts, dsd_state * state, int idx, int lsn, const char * reason, int allow_overwrite)
{
  if (opts == NULL || state == NULL || idx < 0 || idx >= g_lf.entry_count)
    return 0;
  if (lsn < 1 || lsn > 16)
    return 0;

  int lsn1 = ((lsn - 1) & ~1) + 1;
  int lsn2 = lsn1 + 1;
  lf_entry_t * e = &g_lf.entries[idx];

  if (e->is_cap_plus_pair && e->known_ch == lsn1 && e->known_ch2 == lsn2 &&
      lf_freq_match(state->trunk_chan_map[lsn1], e->freq) &&
      lf_freq_match(state->trunk_chan_map[lsn2], e->freq))
    return 0;

  if (!allow_overwrite)
  {
    if (state->trunk_chan_map[lsn1] != 0 && !lf_freq_match(state->trunk_chan_map[lsn1], e->freq))
      return 0;
    if (state->trunk_chan_map[lsn2] != 0 && !lf_freq_match(state->trunk_chan_map[lsn2], e->freq))
      return 0;
    if (e->known_ch != 0)
      return 0;
  }

  int old_ch = e->known_ch;
  int old_ch2 = e->known_ch2;
  uint8_t old_pair = e->is_cap_plus_pair;

  if (allow_overwrite)
  {
    if (old_ch > 0 && old_ch < 0xFFFF && lf_freq_match(state->trunk_chan_map[old_ch], e->freq))
      state->trunk_chan_map[old_ch] = 0;
    if (old_pair && old_ch2 > 0 && old_ch2 < 0xFFFF && lf_freq_match(state->trunk_chan_map[old_ch2], e->freq))
      state->trunk_chan_map[old_ch2] = 0;

    for (int j = 0; j < g_lf.entry_count; j++)
    {
      if (j == idx)
        continue;
      lf_entry_t * o = &g_lf.entries[j];
      int claims = (o->known_ch == lsn1 || o->known_ch == lsn2 ||
                    (o->is_cap_plus_pair && (o->known_ch2 == lsn1 || o->known_ch2 == lsn2)) ||
                    (state->trunk_chan_map[lsn1] != 0 && lf_freq_match(state->trunk_chan_map[lsn1], o->freq)) ||
                    (state->trunk_chan_map[lsn2] != 0 && lf_freq_match(state->trunk_chan_map[lsn2], o->freq)));
      if (claims)
      {
        if (o->known_ch > 0 && o->known_ch < 0xFFFF && lf_freq_match(state->trunk_chan_map[o->known_ch], o->freq))
          state->trunk_chan_map[o->known_ch] = 0;
        if (o->is_cap_plus_pair && o->known_ch2 > 0 && o->known_ch2 < 0xFFFF &&
            lf_freq_match(state->trunk_chan_map[o->known_ch2], o->freq))
          state->trunk_chan_map[o->known_ch2] = 0;
        if (lf_freq_match(state->trunk_chan_map[lsn1], o->freq))
          state->trunk_chan_map[lsn1] = 0;
        if (lf_freq_match(state->trunk_chan_map[lsn2], o->freq))
          state->trunk_chan_map[lsn2] = 0;
        o->known_ch = 0;
        o->known_ch2 = 0;
        o->is_cap_plus_pair = 0;
        o->pending_ch = 0;
        o->pending_hits = 0;
        o->is_cc = 0;
        dmr_cc_scan_sync_csv_chan(o->freq, 0, 0, 0);
        if (g_lf.state == LF_STATE_COMPLETE)
        {
          g_lf.state = LF_STATE_CAP_CAMP_REST;
          g_lf.complete_logged = 0;
        }
      }
    }
  }

  e->known_ch = lsn1;
  e->known_ch2 = lsn2;
  e->is_cap_plus_pair = 1;
  e->pending_ch = 0;
  e->pending_hits = 0;
  dmr_cc_scan_sync_csv_chan(e->freq, lsn1, lsn2, 1);

  state->trunk_chan_map[lsn1] = e->freq;
  state->trunk_chan_map[lsn2] = e->freq;
  if (e->has_col3 && e->color_code >= 0)
  {
    trunk_set_chan_access_code(lsn1, e->color_code);
    trunk_set_chan_access_code(lsn2, e->color_code);
  }

  if (g_lf.cap_cur_rest_lsn == lsn1 || g_lf.cap_cur_rest_lsn == lsn2)
  {
    g_lf.cap_rest_freq = e->freq;
    state->p25_cc_freq = e->freq;
    g_lf.cap_rest_lost_freq = 0;
    g_lf.cap_rest_lost_ms = 0;
    g_lf.xpt_probe_return_freq = 0;
    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = (i == idx) ? 1 : 0;
  }

  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].is_cap_plus && (g_lf.grants[i].chan == lsn1 || g_lf.grants[i].chan == lsn2))
      memset(&g_lf.grants[i], 0, sizeof(g_lf.grants[i]));
  }

  if (old_ch > 0)
  {
    if (old_pair && old_ch2 > 0)
    {
      fprintf(stderr, "\n%s [LCN FINDER] Updated Cap+ LSN %d/%d -> %d/%d for %.6f MHz (%s)%s\n",
              KGRN, old_ch, old_ch2, lsn1, lsn2, (double)e->freq / 1000000.0,
              reason ? reason : "match", KNRM);
    }
    else
    {
      fprintf(stderr, "\n%s [LCN FINDER] Updated Cap+ LSN %d -> %d/%d for %.6f MHz (%s)%s\n",
              KGRN, old_ch, lsn1, lsn2, (double)e->freq / 1000000.0,
              reason ? reason : "match", KNRM);
    }
  }
  else
  {
    fprintf(stderr, "\n%s [LCN FINDER] Confirmed Cap+ LSN %d/%d -> %.6f MHz (%s)%s\n",
            KGRN, lsn1, lsn2, (double)e->freq / 1000000.0,
            reason ? reason : "match", KNRM);
  }

  g_lf.dirty_csv = 1;
  lf_save_csv(opts);
  lf_check_completion(opts, state);
  lf_update_status_text();
  return 1;
}

static int lf_confirm_xpt (dsd_opts * opts, dsd_state * state, int idx, int lcn, const char * reason, int allow_overwrite)
{
  if (opts == NULL || state == NULL || idx < 0 || idx >= g_lf.entry_count)
    return 0;
  if (lcn < 1 || lcn > 8)
    return 0;

  lf_entry_t * e = &g_lf.entries[idx];
  if (!e->is_cap_plus_pair && e->known_ch == lcn &&
      lf_freq_match(state->trunk_chan_map[lcn], e->freq))
    return 0;

  if (!allow_overwrite)
  {
    if (state->trunk_chan_map[lcn] != 0 && !lf_freq_match(state->trunk_chan_map[lcn], e->freq))
      return 0;
    if (e->known_ch != 0)
      return 0;
  }

  int old_ch = e->known_ch;
  int old_ch2 = e->known_ch2;
  uint8_t old_pair = e->is_cap_plus_pair;

  if (allow_overwrite)
  {
    if (old_ch > 0 && old_ch < 0xFFFF && lf_freq_match(state->trunk_chan_map[old_ch], e->freq))
      state->trunk_chan_map[old_ch] = 0;
    if (old_pair && old_ch2 > 0 && old_ch2 < 0xFFFF && lf_freq_match(state->trunk_chan_map[old_ch2], e->freq))
      state->trunk_chan_map[old_ch2] = 0;

    for (int j = 0; j < g_lf.entry_count; j++)
    {
      if (j == idx)
        continue;
      lf_entry_t * o = &g_lf.entries[j];
      int claims = (o->known_ch == lcn ||
                    (o->is_cap_plus_pair && o->known_ch2 == lcn) ||
                    (state->trunk_chan_map[lcn] != 0 && lf_freq_match(state->trunk_chan_map[lcn], o->freq)));
      if (claims)
      {
        if (o->known_ch > 0 && o->known_ch < 0xFFFF && lf_freq_match(state->trunk_chan_map[o->known_ch], o->freq))
          state->trunk_chan_map[o->known_ch] = 0;
        if (o->is_cap_plus_pair && o->known_ch2 > 0 && o->known_ch2 < 0xFFFF &&
            lf_freq_match(state->trunk_chan_map[o->known_ch2], o->freq))
          state->trunk_chan_map[o->known_ch2] = 0;
        if (lf_freq_match(state->trunk_chan_map[lcn], o->freq))
          state->trunk_chan_map[lcn] = 0;
        o->known_ch = 0;
        o->known_ch2 = 0;
        o->is_cap_plus_pair = 0;
        o->pending_ch = 0;
        o->pending_hits = 0;
        o->is_cc = 0;
        dmr_cc_scan_sync_csv_chan(o->freq, 0, 0, 0);
        if (g_lf.state == LF_STATE_COMPLETE)
        {
          g_lf.state = LF_STATE_CAP_CAMP_REST;
          g_lf.complete_logged = 0;
        }
      }
    }
  }

  e->known_ch = lcn;
  e->known_ch2 = 0;
  e->is_cap_plus_pair = 0;
  e->pending_ch = 0;
  e->pending_hits = 0;
  dmr_cc_scan_sync_csv_chan(e->freq, lcn, 0, 0);

  state->trunk_chan_map[lcn] = e->freq;
  if (e->has_col3 && e->color_code >= 0)
    trunk_set_chan_access_code(lcn, e->color_code);

  if (g_lf.xpt_cur_free_lcn == lcn)
  {
    g_lf.cap_rest_freq = e->freq;
    state->p25_cc_freq = e->freq;
    g_lf.cap_rest_lost_freq = 0;
    g_lf.cap_rest_lost_ms = 0;
    g_lf.xpt_probe_return_freq = 0;
    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = (i == idx) ? 1 : 0;
  }

  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].is_xpt && g_lf.grants[i].chan == (uint16_t)lcn)
      memset(&g_lf.grants[i], 0, sizeof(g_lf.grants[i]));
  }

  if (old_ch > 0)
  {
    fprintf(stderr, "\n%s [LCN FINDER] Updated XPT LCN %d -> %d for %.6f MHz (%s)%s\n",
            KGRN, old_ch, lcn, (double)e->freq / 1000000.0,
            reason ? reason : "match", KNRM);
  }
  else
  {
    fprintf(stderr, "\n%s [LCN FINDER] Confirmed XPT LCN %d -> %.6f MHz (%s)%s\n",
            KGRN, lcn, (double)e->freq / 1000000.0,
            reason ? reason : "match", KNRM);
  }

  g_lf.dirty_csv = 1;
  lf_save_csv(opts);
  lf_check_completion(opts, state);
  lf_update_status_text();
  return 1;
}

static void lf_record_grant (uint16_t chan, uint8_t slot, uint32_t tg, uint32_t src,
                             uint8_t is_group, uint8_t is_10bit_tg, uint8_t is_cap_plus, long long now_ms)
{
  if (chan == 0 || tg == 0)
    return;

  int empty_idx = -1;
  int oldest_idx = 0;
  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].chan == 0)
    {
      if (empty_idx < 0)
        empty_idx = i;
      continue;
    }
    if (g_lf.grants[i].ts_ms < g_lf.grants[oldest_idx].ts_ms)
      oldest_idx = i;

    if (g_lf.grants[i].is_cap_plus == is_cap_plus &&
        g_lf.grants[i].chan == chan &&
        g_lf.grants[i].slot == (slot & 1))
    {
      int same_call = (g_lf.grants[i].is_group == is_group) &&
                      ((is_10bit_tg || g_lf.grants[i].is_10bit_tg)
                         ? ((g_lf.grants[i].tg & 0x3FFU) == (tg & 0x3FFU))
                         : (g_lf.grants[i].tg == tg));
      if (same_call)
      {
        if (!is_10bit_tg)
        {
          g_lf.grants[i].tg = tg;
          g_lf.grants[i].is_10bit_tg = 0;
        }
        if (src != 0)
          g_lf.grants[i].src = src;
        g_lf.grants[i].ts_ms = now_ms;
        return;
      }
      g_lf.grants[i].tg = tg;
      g_lf.grants[i].src = src;
      g_lf.grants[i].is_group = is_group;
      g_lf.grants[i].is_10bit_tg = is_10bit_tg;
      g_lf.grants[i].ts_ms = now_ms;
      return;
    }
  }

  int dst = (empty_idx >= 0) ? empty_idx : oldest_idx;
  g_lf.grants[dst].chan = chan;
  g_lf.grants[dst].slot = (uint8_t)(slot & 1);
  g_lf.grants[dst].tg = tg;
  g_lf.grants[dst].src = src;
  g_lf.grants[dst].is_group = is_group;
  g_lf.grants[dst].is_10bit_tg = is_10bit_tg;
  g_lf.grants[dst].is_cap_plus = is_cap_plus;
  g_lf.grants[dst].is_xpt = 0;
  g_lf.grants[dst].is_xpt_hash = 0;
  g_lf.grants[dst].ts_ms = now_ms;
}

static void lf_record_xpt_grant (uint16_t lcn, uint8_t slot, uint32_t tg, uint32_t src,
                                 uint8_t is_group, uint8_t is_xpt_hash, long long now_ms)
{
  if (lcn < 1 || lcn > 8 || tg == 0)
    return;

  uint8_t s = (uint8_t)(slot & 1);
  int empty_idx = -1;
  int oldest_idx = 0;
  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].chan == 0)
    {
      if (empty_idx < 0)
        empty_idx = i;
      continue;
    }
    if (g_lf.grants[i].ts_ms < g_lf.grants[oldest_idx].ts_ms)
      oldest_idx = i;

    if (g_lf.grants[i].is_xpt &&
        g_lf.grants[i].chan == lcn &&
        g_lf.grants[i].slot == s)
    {
      int same_call = 0;
      if (g_lf.grants[i].is_group == is_group)
      {
        if (is_group)
          same_call = (g_lf.grants[i].tg == tg);
        else if (g_lf.grants[i].is_xpt_hash && is_xpt_hash)
          same_call = ((g_lf.grants[i].tg & 0xFFU) == (tg & 0xFFU));
        else if (g_lf.grants[i].is_xpt_hash && !is_xpt_hash)
          same_call = ((g_lf.grants[i].tg & 0xFFU) == lf_xpt_priv_hash(tg));
        else if (!g_lf.grants[i].is_xpt_hash && is_xpt_hash)
          same_call = (lf_xpt_priv_hash(g_lf.grants[i].tg) == (tg & 0xFFU));
        else
          same_call = ((g_lf.grants[i].tg & 0xFFFFU) == (tg & 0xFFFFU));
      }

      if (same_call)
      {
        /* Never downgrade a full FLCO 0x09 grant to a hash-only CSBK 0x0A entry */
        if (!is_xpt_hash)
        {
          g_lf.grants[i].tg = tg;
          g_lf.grants[i].is_xpt_hash = 0;
        }
        if (src != 0)
          g_lf.grants[i].src = src;
        g_lf.grants[i].ts_ms = now_ms;
        return;
      }

      g_lf.grants[i].tg = tg;
      g_lf.grants[i].src = src;
      g_lf.grants[i].is_group = is_group;
      g_lf.grants[i].is_cap_plus = 0;
      g_lf.grants[i].is_xpt = 1;
      g_lf.grants[i].is_xpt_hash = is_xpt_hash;
      g_lf.grants[i].ts_ms = now_ms;
      return;
    }
  }

  int dst = (empty_idx >= 0) ? empty_idx : oldest_idx;
  g_lf.grants[dst].chan = lcn;
  g_lf.grants[dst].slot = s;
  g_lf.grants[dst].tg = tg;
  g_lf.grants[dst].src = src;
  g_lf.grants[dst].is_group = is_group;
  g_lf.grants[dst].is_10bit_tg = 0;
  g_lf.grants[dst].is_cap_plus = 0;
  g_lf.grants[dst].is_xpt = 1;
  g_lf.grants[dst].is_xpt_hash = is_xpt_hash;
  g_lf.grants[dst].ts_ms = now_ms;
}

static int lf_start_t3_probe (dsd_opts * opts, dsd_state * state)
{
  if (!lf_can_tune(opts) || g_lf.entry_count <= 0)
    return 0;

  int total_elig = lf_count_unmapped(1);
  if (total_elig <= 0)
    return 0;

  memset(g_lf.probe_tried, 0, sizeof(g_lf.probe_tried));
  if (g_lf.probe_start_idx < 0 || g_lf.probe_start_idx >= g_lf.entry_count)
    g_lf.probe_start_idx = 0;

  int picked = -1;
  int best_snr = -1;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    lf_entry_t * e = &g_lf.entries[i];
    if (e->known_ch == 0 && !(e->is_cc && lf_freq_match(e->freq, g_lf.t3_cc_freq)))
    {
      int snr = lf_fft_freq_snr_db(opts, e->freq);
      if (snr >= 7 && snr > best_snr)
      {
        best_snr = snr;
        picked = i;
      }
    }
  }
  if (picked < 0)
  {
    for (int offset = 0; offset < g_lf.entry_count; offset++)
    {
      int idx = (g_lf.probe_start_idx + offset) % g_lf.entry_count;
      lf_entry_t * e = &g_lf.entries[idx];
      if (e->known_ch == 0 && !(e->is_cc && lf_freq_match(e->freq, g_lf.t3_cc_freq)))
      {
        picked = idx;
        break;
      }
    }
  }
  if (picked >= 0)
  {
    g_lf.state = LF_STATE_T3_PROBING;
    g_lf.probe_idx = picked;
    g_lf.probe_checked = 1;
    g_lf.probe_tried[picked] = 1;
    g_lf.probe_start_idx = (picked + 1) % g_lf.entry_count;
    lf_tune(opts, state, g_lf.entries[picked].freq);
    lf_update_status_text();
    return 1;
  }
  return 0;
}

static int lf_advance_t3_probe (dsd_opts * opts, dsd_state * state)
{
  int total_elig = lf_count_unmapped(1);
  if (total_elig <= 0 || g_lf.probe_checked >= total_elig)
  {
    if (g_lf.t3_cc_freq != 0)
    {
      g_lf.state = (lf_count_unmapped(0) == 0) ? LF_STATE_COMPLETE : LF_STATE_T3_CAMP_CC;
      int tuned = lf_tune(opts, state, g_lf.t3_cc_freq);
      lf_update_status_text();
      return tuned;
    }
    else
    {
      g_lf.state = LF_STATE_HUNTING;
      lf_update_status_text();
      return 0;
    }
  }

  int picked = -1;
  int best_snr = -1;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (g_lf.probe_tried[i])
      continue;
    lf_entry_t * e = &g_lf.entries[i];
    if (e->known_ch == 0 && !(e->is_cc && lf_freq_match(e->freq, g_lf.t3_cc_freq)))
    {
      int snr = lf_fft_freq_snr_db(opts, e->freq);
      if (snr >= 7 && snr > best_snr)
      {
        best_snr = snr;
        picked = i;
      }
    }
  }
  if (picked < 0)
  {
    for (int offset = 1; offset <= g_lf.entry_count; offset++)
    {
      int idx = (g_lf.probe_idx + offset) % g_lf.entry_count;
      if (g_lf.probe_tried[idx])
        continue;
      lf_entry_t * e = &g_lf.entries[idx];
      if (e->known_ch == 0 && !(e->is_cc && lf_freq_match(e->freq, g_lf.t3_cc_freq)))
      {
        picked = idx;
        break;
      }
    }
  }
  if (picked >= 0)
  {
    g_lf.probe_idx = picked;
    g_lf.probe_checked++;
    g_lf.probe_tried[picked] = 1;
    int tuned = lf_tune(opts, state, g_lf.entries[picked].freq);
    lf_update_status_text();
    return tuned;
  }

  if (g_lf.t3_cc_freq != 0)
  {
    g_lf.state = LF_STATE_T3_CAMP_CC;
    int tuned = lf_tune(opts, state, g_lf.t3_cc_freq);
    lf_update_status_text();
    return tuned;
  }
  return 0;
}

static int lf_start_cap_probe (dsd_opts * opts, dsd_state * state)
{
  if (!lf_can_tune(opts) || lf_count_unmapped(0) <= 0)
    return 0;

  long int skip_f = (g_lf.cap_rest_freq != 0) ? g_lf.cap_rest_freq :
                    ((g_lf.sys_type == LF_SYS_XPT) ? g_lf.xpt_probe_return_freq : 0);

  memset(g_lf.probe_tried, 0, sizeof(g_lf.probe_tried));
  if (g_lf.probe_start_idx < 0 || g_lf.probe_start_idx >= g_lf.entry_count)
    g_lf.probe_start_idx = 0;

  int picked = -1;
  int best_snr = -1;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    lf_entry_t * e = &g_lf.entries[i];
    if (e->known_ch == 0 && !lf_freq_match(e->freq, skip_f))
    {
      int snr = lf_fft_freq_snr_db(opts, e->freq);
      if (snr >= 7 && snr > best_snr)
      {
        best_snr = snr;
        picked = i;
      }
    }
  }
  if (picked < 0)
  {
    for (int offset = 0; offset < g_lf.entry_count; offset++)
    {
      int idx = (g_lf.probe_start_idx + offset) % g_lf.entry_count;
      lf_entry_t * e = &g_lf.entries[idx];
      if (e->known_ch == 0 && !lf_freq_match(e->freq, skip_f))
      {
        picked = idx;
        break;
      }
    }
  }
  if (picked >= 0)
  {
    g_lf.state = LF_STATE_CAP_PROBING;
    g_lf.probe_idx = picked;
    g_lf.probe_checked = 1;
    g_lf.probe_tried[picked] = 1;
    g_lf.probe_start_idx = (picked + 1) % g_lf.entry_count;
    lf_tune(opts, state, g_lf.entries[picked].freq);
    lf_update_status_text();
    return 1;
  }
  return 0;
}

static int lf_begin_cap_hunt_rest (dsd_opts * opts, dsd_state * state, int prefer_unmapped)
{
  g_lf.cap_rest_freq = 0;
  g_lf.state = LF_STATE_CAP_HUNT_REST;
  g_lf.hunt_pass = 1;
  for (int i = 0; i < g_lf.entry_count; i++)
    g_lf.entries[i].is_cc = 0;

  if (g_lf.entry_count <= 0)
  {
    g_lf.cap_hunt_unmapped_left = 0;
    lf_update_status_text();
    return 0;
  }

  long long now_ms = lf_now_ms();
  int unmapped_cnt = lf_count_unmapped(0);
  int cur_idx = lf_find_entry_by_freq(g_lf.cur_tuned_freq);
  int start_idx = (cur_idx >= 0) ? cur_idx : g_lf.hunt_idx;
  int picked = -1;

  if (prefer_unmapped && unmapped_cnt > 0)
  {
    int best_snr = -1;
    for (int i = 0; i < g_lf.entry_count; i++)
    {
      lf_entry_t * e = &g_lf.entries[i];
      if (e->known_ch == 0 && !lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
          lf_fft_cooldown_ok(e, now_ms))
      {
        int snr = lf_fft_freq_snr_db(opts, e->freq);
        if (snr >= 7 && snr > best_snr)
        {
          best_snr = snr;
          picked = i;
        }
      }
    }
    if (picked < 0)
    {
      for (int step = 1; step <= g_lf.entry_count; step++)
      {
        int idx = (start_idx + step) % g_lf.entry_count;
        if (g_lf.entries[idx].known_ch == 0 && !lf_freq_match(g_lf.entries[idx].freq, g_lf.cur_tuned_freq))
        {
          picked = idx;
          break;
        }
      }
    }
    g_lf.cap_hunt_unmapped_left = (picked >= 0) ? (unmapped_cnt - 1) : 0;
  }
  else
  {
    g_lf.cap_hunt_unmapped_left = 0;
  }

  if (picked < 0)
  {
    int best_snr = -1;
    for (int i = 0; i < g_lf.entry_count; i++)
    {
      lf_entry_t * e = &g_lf.entries[i];
      if (!lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
          lf_fft_cooldown_ok(e, now_ms))
      {
        int snr = lf_fft_freq_snr_db(opts, e->freq);
        if (snr >= 7 && snr > best_snr)
        {
          best_snr = snr;
          picked = i;
        }
      }
    }
  }

  if (picked < 0)
    picked = (start_idx + 1) % g_lf.entry_count;

  g_lf.hunt_idx = picked;
  int tuned = lf_tune(opts, state, g_lf.entries[picked].freq);
  lf_update_status_text();
  return tuned;
}

static int lf_advance_cap_probe (dsd_opts * opts, dsd_state * state)
{
  long int skip_f = (g_lf.cap_rest_freq != 0) ? g_lf.cap_rest_freq :
                    ((g_lf.sys_type == LF_SYS_XPT) ? g_lf.xpt_probe_return_freq : 0);
  int total_unmapped = lf_count_unmapped(0);
  int total_elig = 0;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (g_lf.entries[i].known_ch == 0 && !lf_freq_match(g_lf.entries[i].freq, skip_f))
      total_elig++;
  }
  if (total_elig <= 0 || g_lf.probe_checked >= total_elig)
  {
    int tuned = 0;
    if (total_unmapped == 0)
    {
      lf_check_completion(opts, state);
    }
    else if (g_lf.cap_rest_freq != 0)
    {
      g_lf.state = LF_STATE_CAP_CAMP_REST;
      tuned = lf_tune(opts, state, g_lf.cap_rest_freq);
    }
    else if (g_lf.sys_type == LF_SYS_XPT && g_lf.xpt_probe_return_freq != 0)
    {
      long int ret_f = g_lf.xpt_probe_return_freq;
      g_lf.xpt_probe_return_freq = 0;
      g_lf.state = LF_STATE_CAP_HUNT_REST;
      g_lf.hunt_pass = 1;
      int ridx = lf_find_entry_by_freq(ret_f);
      if (ridx >= 0)
        g_lf.hunt_idx = ridx;
      tuned = lf_tune(opts, state, ret_f);
    }
    else
    {
      tuned = lf_begin_cap_hunt_rest(opts, state, 1);
    }
    lf_update_status_text();
    return tuned;
  }

  int picked = -1;
  int best_snr = -1;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (g_lf.probe_tried[i])
      continue;
    lf_entry_t * e = &g_lf.entries[i];
    if (e->known_ch == 0 && !lf_freq_match(e->freq, skip_f))
    {
      int snr = lf_fft_freq_snr_db(opts, e->freq);
      if (snr >= 7 && snr > best_snr)
      {
        best_snr = snr;
        picked = i;
      }
    }
  }
  if (picked < 0)
  {
    for (int offset = 1; offset <= g_lf.entry_count; offset++)
    {
      int idx = (g_lf.probe_idx + offset) % g_lf.entry_count;
      if (g_lf.probe_tried[idx])
        continue;
      lf_entry_t * e = &g_lf.entries[idx];
      if (e->known_ch == 0 && !lf_freq_match(e->freq, skip_f))
      {
        picked = idx;
        break;
      }
    }
  }
  if (picked >= 0)
  {
    g_lf.probe_idx = picked;
    g_lf.probe_checked++;
    g_lf.probe_tried[picked] = 1;
    int tuned = lf_tune(opts, state, g_lf.entries[picked].freq);
    lf_update_status_text();
    return tuned;
  }

  if (total_unmapped == 0)
  {
    lf_check_completion(opts, state);
    return 0;
  }
  if (g_lf.cap_rest_freq != 0)
  {
    g_lf.state = LF_STATE_CAP_CAMP_REST;
    int tuned = lf_tune(opts, state, g_lf.cap_rest_freq);
    lf_update_status_text();
    return tuned;
  }
  if (g_lf.sys_type == LF_SYS_XPT && g_lf.xpt_probe_return_freq != 0)
  {
    long int ret_f = g_lf.xpt_probe_return_freq;
    g_lf.xpt_probe_return_freq = 0;
    g_lf.state = LF_STATE_CAP_HUNT_REST;
    g_lf.hunt_pass = 1;
    int ridx = lf_find_entry_by_freq(ret_f);
    if (ridx >= 0)
      g_lf.hunt_idx = ridx;
    int tuned = lf_tune(opts, state, ret_f);
    lf_update_status_text();
    return tuned;
  }
  return lf_begin_cap_hunt_rest(opts, state, 1);
}

void dmr_lcn_finder_reset (void)
{
  memset(&g_lf, 0, sizeof(g_lf));
  for (int i = 0; i < LF_MAX_FREQS; i++)
    g_lf.entries[i].color_code = -1;
}

void dmr_lcn_finder_sync_csv_chan (long int freq, int ch)
{
  int idx = lf_find_entry_by_freq(freq);
  if (idx < 0)
    return;
  lf_entry_t * e = &g_lf.entries[idx];
  e->known_ch = (ch > 0) ? ch : 0;
  e->known_ch2 = 0;
  e->is_cap_plus_pair = 0;
  e->pending_ch = 0;
  e->pending_hits = 0;
}

void dmr_lcn_finder_set_header (const char * header_line)
{
  if (header_line == NULL || header_line[0] == '\0')
    return;
  snprintf(g_lf.csv_header, sizeof(g_lf.csv_header), "%s", header_line);
  g_lf.has_csv_header = 1;
}

void dmr_lcn_finder_register_csv_row (long int chan_num, long int freq, int cc_val, const char * col3_raw)
{
  if (freq <= 0)
    return;

  int idx = lf_find_entry_by_freq(freq);
  if (idx >= 0)
  {
    lf_entry_t * e = &g_lf.entries[idx];
    if (chan_num > 0)
    {
      if (e->known_ch == 0)
      {
        e->known_ch = (int)chan_num;
      }
      else if (chan_num == e->known_ch + 1 && (e->known_ch & 1) == 1 && e->known_ch <= 31)
      {
        e->known_ch2 = (int)chan_num;
        e->is_cap_plus_pair = 1;
      }
      else if (e->known_ch == chan_num + 1 && (chan_num & 1) == 1 && chan_num <= 31)
      {
        e->known_ch2 = e->known_ch;
        e->known_ch = (int)chan_num;
        e->is_cap_plus_pair = 1;
      }
    }
    if (cc_val >= 0 && e->color_code < 0)
      e->color_code = cc_val;
    if (col3_raw != NULL && col3_raw[0] != '\0' && !e->has_col3)
    {
      snprintf(e->col3, sizeof(e->col3), "%s", col3_raw);
      e->has_col3 = 1;
    }
    return;
  }

  if (g_lf.entry_count >= LF_MAX_FREQS)
    return;

  lf_entry_t * e = &g_lf.entries[g_lf.entry_count++];
  memset(e, 0, sizeof(*e));
  e->freq = freq;
  e->known_ch = (chan_num > 0) ? (int)chan_num : 0;
  e->from_csv = 1;
  e->color_code = (cc_val >= 0 && cc_val <= 63) ? cc_val : -1;
  if (col3_raw != NULL && col3_raw[0] != '\0')
  {
    snprintf(e->col3, sizeof(e->col3), "%s", col3_raw);
    e->has_col3 = 1;
  }
}

void dmr_lcn_finder_start (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL)
    return;

  if (opts->dmr_cc_scan == 1)
    dmr_cc_scan_stop(opts, state);

  opts->dmr_lcn_finder = 1;
  opts->scanner_mode = 0;
  if (state->event_history_s != NULL)
  {
    init_event_history(&state->event_history_s[0], 0, 1);
    init_event_history(&state->event_history_s[1], 0, 1);
  }

  lf_sync_entries_from_state(state);
  lf_clear_grants();
  g_lf.sys_type = LF_SYS_UNKNOWN;
  g_lf.t3_syscode = 0;
  g_lf.t3_cc_freq = 0;
  g_lf.cap_cur_rest_lsn = 0;
  g_lf.cap_rest_freq = 0;
  g_lf.cap_rest_lost_freq = 0;
  g_lf.cap_rest_lost_ms = 0;
  g_lf.complete_logged = 0;
  g_lf.probe_syscode = 0;
  g_lf.tuned_since_tick = 0;
  g_lf.probe_match_ch = 0;
  g_lf.probe_match_hits = 0;
  g_lf.probe_match_first_ms = 0;
  g_lf.pclear_pending_lpcn = 0;
  g_lf.pclear_pending_hits = 0;
  g_lf.cap_slot_voice_ms[0] = 0;
  g_lf.cap_slot_voice_ms[1] = 0;
  g_lf.cap_status_seen_slot[0] = 0;
  g_lf.cap_status_seen_slot[1] = 0;
  memset(g_lf.cap_last_busy, 0, sizeof(g_lf.cap_last_busy));
  g_lf.cap_last_status_on_freq_ms = 0;
  g_lf.cap_idle_rest_lsn = 0;
  g_lf.cap_idle_rest_bursts = 0;
  g_lf.cap_idle_rest_frames = 0;
  g_lf.cap_idle_rest_first_ms = 0;
  g_lf.cap_idle_rest_last_ms = 0;
  g_lf.xpt_cur_free_lcn = 0;
  g_lf.xpt_sig_on_freq = 0;
  g_lf.xpt_foreign_on_freq = 0;
  memset(g_lf.xpt_lsn_null, 0, sizeof(g_lf.xpt_lsn_null));
  memset(g_lf.xpt_bank_ts_ms, 0, sizeof(g_lf.xpt_bank_ts_ms));
  g_lf.xpt_probe_return_freq = 0;
  g_lf.t3_cc_lpcn_last_try_ms = 0;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    g_lf.entries[i].is_cc = 0;
    g_lf.entries[i].pending_ch = 0;
    g_lf.entries[i].pending_hits = 0;
  }

  if (g_lf.entry_count == 0)
  {
    g_lf.state = LF_STATE_IDLE;
    lf_update_status_text();
    fprintf(stderr, "%s[LCN FINDER] No frequencies loaded. Pass -C <file.csv>.%s\n", KYEL, KNRM);
    return;
  }

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f == 0 && state->p25_cc_freq != 0)
    cur_f = state->p25_cc_freq;
  g_lf.cur_tuned_freq = cur_f;
  g_lf.tune_time_ms = lf_now_ms() - 1000;
  g_lf.last_dmr_sync_ms = lf_now_ms();

  if (state->dmr_t3_syscode != 0 && state->p25_cc_freq != 0 && lf_find_entry_by_freq(state->p25_cc_freq) >= 0)
  {
    g_lf.sys_type = LF_SYS_T3;
    g_lf.t3_syscode = (uint16_t)state->dmr_t3_syscode;
    g_lf.t3_cc_freq = state->p25_cc_freq;
    int cc_idx = lf_find_entry_by_freq(g_lf.t3_cc_freq);
    if (cc_idx >= 0)
      g_lf.entries[cc_idx].is_cc = 1;
    if (lf_count_unmapped(0) == 0)
    {
      g_lf.state = LF_STATE_COMPLETE;
    }
    else
    {
      g_lf.state = LF_STATE_T3_CAMP_CC;
      if (!lf_freq_match(cur_f, g_lf.t3_cc_freq))
        lf_tune(opts, state, g_lf.t3_cc_freq);
    }
  }
  else if (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 || state->dmr_rest_channel > 0)
  {
    g_lf.sys_type = LF_SYS_CAP_PLUS;
    g_lf.cap_cur_rest_lsn = (state->dmr_rest_channel > 0) ? state->dmr_rest_channel : 0;
    if (g_lf.cap_cur_rest_lsn > 0 && state->trunk_chan_map[g_lf.cap_cur_rest_lsn] != 0)
      g_lf.cap_rest_freq = state->trunk_chan_map[g_lf.cap_cur_rest_lsn];
    if (lf_count_unmapped(0) == 0)
    {
      g_lf.state = LF_STATE_COMPLETE;
    }
    else if (g_lf.cap_rest_freq != 0)
    {
      g_lf.state = LF_STATE_CAP_CAMP_REST;
      if (!lf_freq_match(cur_f, g_lf.cap_rest_freq))
        lf_tune(opts, state, g_lf.cap_rest_freq);
    }
    else
    {
      lf_begin_cap_hunt_rest(opts, state, 0);
    }
  }
  else if (strncmp(state->dmr_branding_sub, "XPT", 3) == 0 ||
           (state->dmr_xpt_free_lcn >= 1 && state->dmr_xpt_free_lcn <= 8))
  {
    g_lf.sys_type = LF_SYS_XPT;
    g_lf.xpt_cur_free_lcn = (state->dmr_xpt_free_lcn >= 1 && state->dmr_xpt_free_lcn <= 8)
                              ? state->dmr_xpt_free_lcn : 0;
    if (g_lf.xpt_cur_free_lcn > 0 && state->trunk_chan_map[g_lf.xpt_cur_free_lcn] != 0)
      g_lf.cap_rest_freq = state->trunk_chan_map[g_lf.xpt_cur_free_lcn];
    if (lf_count_unmapped(0) == 0)
    {
      g_lf.state = LF_STATE_COMPLETE;
    }
    else if (g_lf.cap_rest_freq != 0)
    {
      for (int i = 0; i < g_lf.entry_count; i++)
        g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, g_lf.cap_rest_freq) ? 1 : 0;
      g_lf.state = LF_STATE_CAP_CAMP_REST;
      if (!lf_freq_match(cur_f, g_lf.cap_rest_freq))
        lf_tune(opts, state, g_lf.cap_rest_freq);
    }
    else if (cur_f > 0 && lf_find_entry_by_freq(cur_f) >= 0)
    {
      g_lf.state = LF_STATE_CAP_HUNT_REST;
      g_lf.hunt_idx = lf_find_entry_by_freq(cur_f);
      g_lf.hunt_pass = 1;
      g_lf.cap_hunt_unmapped_left = lf_count_unmapped(0);
      g_lf.tune_time_ms = lf_now_ms();
    }
    else
    {
      lf_begin_cap_hunt_rest(opts, state, 0);
    }
  }
  else
  {
    if (lf_count_unmapped(0) == 0)
    {
      g_lf.state = LF_STATE_COMPLETE;
    }
    else
    {
      g_lf.state = LF_STATE_HUNTING;
      g_lf.hunt_idx = 0;
      g_lf.hunt_pass = 0;
      if (cur_f <= 0 || lf_find_entry_by_freq(cur_f) < 0)
        lf_tune(opts, state, g_lf.entries[0].freq);
      else
      {
        g_lf.hunt_idx = lf_find_entry_by_freq(cur_f);
        g_lf.tune_time_ms = lf_now_ms();
      }
    }
  }

  if (dmr_lcn_finder_blocks_trunking(opts))
  {
    opts->p25_is_tuned = 0;
    state->p25_vc_freq[0] = 0;
    state->p25_vc_freq[1] = 0;
  }

  if (g_lf.state == LF_STATE_COMPLETE && g_lf.dirty_csv)
  {
    lf_save_csv(opts);
    g_lf.dirty_csv = 0;
  }

  lf_update_status_text();
  fprintf(stderr, "%s[LCN FINDER] Started (%d/%d mapped).%s\n",
          KGRN, lf_count_mapped(0), g_lf.entry_count, KNRM);
}

void dmr_lcn_finder_stop (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL)
    return;

  int was_complete = (g_lf.state == LF_STATE_COMPLETE);
  int was_blocking = dmr_lcn_finder_blocks_trunking(opts);
  opts->dmr_lcn_finder = 0;
  if (!was_complete)
    g_lf.state = LF_STATE_IDLE;
  if (state != NULL && state->event_history_s != NULL)
  {
    init_event_history(&state->event_history_s[0], 0, 1);
    init_event_history(&state->event_history_s[1], 0, 1);
  }

  if (g_lf.dirty_csv)
  {
    lf_save_csv(opts);
    g_lf.dirty_csv = 0;
  }
  lf_update_status_text();

  if (was_blocking && state != NULL && opts->p25_trunk == 1)
  {
    opts->p25_is_tuned = 0;
    state->p25_vc_freq[0] = 0;
    state->p25_vc_freq[1] = 0;
    if (g_lf.sys_type == LF_SYS_T3 && g_lf.t3_cc_freq != 0)
      state->p25_cc_freq = g_lf.t3_cc_freq;
    else if (g_lf.sys_type == LF_SYS_CAP_PLUS && g_lf.cap_rest_freq != 0)
      state->p25_cc_freq = g_lf.cap_rest_freq;
    if (state->p25_cc_freq != 0)
      lf_tune(opts, state, state->p25_cc_freq);
    state->last_cc_sync_time = time(NULL);
  }

  fprintf(stderr, "%s[LCN FINDER] Stopped (%d/%d mapped).%s\n",
          KYEL, lf_count_mapped(0), g_lf.entry_count, KNRM);
}

void dmr_lcn_finder_toggle (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL)
    return;
  if (opts->dmr_lcn_finder == 1)
    dmr_lcn_finder_stop(opts, state);
  else
    dmr_lcn_finder_start(opts, state);
}

void dmr_lcn_finder_rescan (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL)
    return;

  if (g_lf.entry_count == 0)
    lf_sync_entries_from_state(state);

  for (int ch = 1; ch < 0xFFFF; ch++)
  {
    if (state->trunk_chan_map[ch] != 0 && lf_find_entry_by_freq(state->trunk_chan_map[ch]) >= 0)
      state->trunk_chan_map[ch] = 0;
  }

  int cleared = 0;
  for (int i = 0; i < g_lf.entry_count; i++)
  {
    if (g_lf.entries[i].known_ch != 0)
      cleared++;
    g_lf.entries[i].known_ch = 0;
    g_lf.entries[i].known_ch2 = 0;
    g_lf.entries[i].is_cap_plus_pair = 0;
    g_lf.entries[i].pending_ch = 0;
    g_lf.entries[i].pending_hits = 0;
    g_lf.entries[i].is_cc = 0;
  }

  trunk_set_t3_cc_lpcn(0);
  g_lf.dirty_csv = 0;

  fprintf(stderr, "%s[LCN FINDER] Cleared %d existing mappings - rescanning all frequencies.%s\n",
          KYEL, cleared, KNRM);

  dmr_lcn_finder_start(opts, state);
}

int dmr_lcn_finder_is_audio_muted (const dsd_opts * opts)
{
  if (opts != NULL && opts->dmr_cc_scan == 1)
    return 1;
  if (opts == NULL || opts->dmr_lcn_finder == 0 || g_lf.entry_count <= 1 || !lf_can_tune(opts))
    return 0;

  switch (g_lf.state)
  {
    case LF_STATE_HUNTING:
    case LF_STATE_CAP_HUNT_REST:
    case LF_STATE_T3_PROBING:
    case LF_STATE_CAP_PROBING:
      return 1;
    default:
      return 0;
  }
}

int dmr_lcn_finder_blocks_trunking (const dsd_opts * opts)
{
  if (opts != NULL && opts->dmr_cc_scan == 1)
    return 1;
  if (opts == NULL || opts->dmr_lcn_finder == 0)
    return 0;
  if (g_lf.state == LF_STATE_COMPLETE)
    return 0;
  if (g_lf.sys_type == LF_SYS_T3 && g_lf.t3_cc_freq != 0 &&
      g_lf.state == LF_STATE_T3_CAMP_CC && lf_count_unmapped(1) == 0)
    return 0;
  return 1;
}

int dmr_lcn_finder_has_unmapped (void)
{
  return (g_lf.entry_count > 0 && lf_count_unmapped(0) > 0) ? 1 : 0;
}

int dmr_lcn_finder_tick (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return 0;

  if (g_lf.entry_count <= 0)
  {
    lf_update_status_text();
    return 0;
  }

  long long now_ms = lf_now_ms();
  lf_expire_grants(now_ms);
  lf_update_status_text();

  if (!lf_can_tune(opts))
    return 0;

#ifdef USE_RTLSDR
  if (opts->audio_in_type == 3 && opts->spyserver_enabled == 1 &&
      spyserver_get_error(NULL, 0, NULL, NULL) != 0)
  {
    g_lf.tune_time_ms = now_ms;
    if (g_lf.comp_wait_start_ms > 0)
      g_lf.comp_wait_start_ms = now_ms;
    if (g_lf.last_dmr_sync_ms > 0)
      g_lf.last_dmr_sync_ms = now_ms;
    if (g_lf.cap_idle_rest_first_ms > 0)
      g_lf.cap_idle_rest_first_ms = now_ms;
    return 0;
  }
#endif

  if (g_lf.tuned_since_tick)
  {
    g_lf.tuned_since_tick = 0;
    return 1;
  }

  if (g_lf.state == LF_STATE_COMPLETE || lf_count_unmapped(0) == 0)
  {
    if (g_lf.state != LF_STATE_COMPLETE)
      lf_check_completion(opts, state);
    return 0;
  }

  if (g_lf.state == LF_STATE_HUNTING)
  {
    if (g_lf.entry_count <= 1)
      return 0;
    if (!g_lf.dmr_seen_on_freq && (now_ms - g_lf.tune_time_ms) >= 300)
    {
      int cur_snr = lf_fft_freq_snr_db(opts, g_lf.cur_tuned_freq);
      if (cur_snr >= 0 && cur_snr < 6)
      {
        int best_idx = -1;
        int best_snr = -1;
        for (int i = 0; i < g_lf.entry_count; i++)
        {
          lf_entry_t * e = &g_lf.entries[i];
          if (!lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
              lf_fft_cooldown_ok(e, now_ms))
          {
            int snr = lf_fft_freq_snr_db(opts, e->freq);
            if (snr >= 10 && snr > best_snr)
            {
              best_snr = snr;
              best_idx = i;
            }
          }
        }
        if (best_idx >= 0)
        {
          int tuned = lf_tune(opts, state, g_lf.entries[best_idx].freq);
          lf_update_status_text();
          return tuned;
        }
      }
    }
    long long limit = (g_lf.hunt_pass == 0)
                        ? (g_lf.dmr_seen_on_freq ? LF_HUNT_DMR_EXT_MS : LF_HUNT_FAST_MS)
                        : LF_HUNT_SLOW_MS;
    if ((now_ms - g_lf.tune_time_ms) >= limit)
    {
      int best_idx = -1;
      int best_snr = -1;
      for (int i = 0; i < g_lf.entry_count; i++)
      {
        lf_entry_t * e = &g_lf.entries[i];
        if (!lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
            lf_fft_cooldown_ok(e, now_ms))
        {
          int snr = lf_fft_freq_snr_db(opts, e->freq);
          if (snr >= 7 && snr > best_snr)
          {
            best_snr = snr;
            best_idx = i;
          }
        }
      }
      int target_idx;
      if (best_idx >= 0)
      {
        target_idx = best_idx;
      }
      else
      {
        g_lf.hunt_idx++;
        if (g_lf.hunt_idx >= g_lf.entry_count)
        {
          g_lf.hunt_idx = 0;
          g_lf.hunt_pass++;
        }
        if (lf_freq_match(g_lf.entries[g_lf.hunt_idx].freq, g_lf.cur_tuned_freq))
        {
          g_lf.hunt_idx++;
          if (g_lf.hunt_idx >= g_lf.entry_count)
          {
            g_lf.hunt_idx = 0;
            g_lf.hunt_pass++;
          }
        }
        target_idx = g_lf.hunt_idx;
      }
      int tuned = lf_tune(opts, state, g_lf.entries[target_idx].freq);
      lf_update_status_text();
      return tuned;
    }
    return 0;
  }

  if (g_lf.state == LF_STATE_T3_WAIT_COMP)
  {
    if ((now_ms - g_lf.comp_wait_start_ms) >= LF_T3_COMP_WAIT_MS)
    {
      /* Only start probing if we didn't just match on CC */
      if (lf_start_t3_probe(opts, state))
        return 1;
      g_lf.state = LF_STATE_T3_CAMP_CC;
      lf_update_status_text();
    }
    return 0;
  }

  if (g_lf.state == LF_STATE_T3_PROBING)
  {
    if (!g_lf.dmr_seen_on_freq && (now_ms - g_lf.tune_time_ms) >= 300)
    {
      int cur_snr = lf_fft_freq_snr_db(opts, g_lf.cur_tuned_freq);
      if (cur_snr >= 0 && cur_snr < 4)
        return lf_advance_t3_probe(opts, state);
    }
    long long limit = g_lf.dmr_seen_on_freq ? lf_probe_active_ms(opts) : lf_probe_dead_ms(opts);
    if ((now_ms - g_lf.tune_time_ms) >= limit)
      return lf_advance_t3_probe(opts, state);
    return 0;
  }

  if (g_lf.state == LF_STATE_T3_PROBE_CC_LPCN)
  {
    int dead_vc = (!g_lf.dmr_seen_on_freq && (now_ms - g_lf.tune_time_ms) >= LF_PROBE_CC_LPCN_MS);
    int lost_vc = (g_lf.dmr_seen_on_freq && (now_ms - g_lf.last_dmr_sync_ms) >= LF_PROBE_CC_LPCN_IDLE_MS);
    int cap_vc  = ((now_ms - g_lf.tune_time_ms) >= LF_PROBE_CC_LPCN_MAX_MS);
    if (dead_vc || lost_vc || cap_vc)
    {
      g_lf.t3_cc_lpcn_last_try_ms = now_ms;
      g_lf.state = LF_STATE_T3_CAMP_CC;
      int tuned = (g_lf.t3_cc_freq != 0) ? lf_tune(opts, state, g_lf.t3_cc_freq) : 0;
      lf_update_status_text();
      return tuned;
    }
    return 0;
  }

  if (g_lf.state == LF_STATE_T3_CAMP_CC)
  {
    if (!dmr_lcn_finder_blocks_trunking(opts))
      return 0;
    if (g_lf.entry_count <= 1)
      return 0;
    if (g_lf.last_dmr_sync_ms > 0 &&
        (now_ms - g_lf.tune_time_ms) >= LF_T3_CC_LOST_MS &&
        (now_ms - g_lf.last_dmr_sync_ms) >= LF_T3_CC_LOST_MS)
    {
      g_lf.t3_cc_freq = 0;
      for (int i = 0; i < g_lf.entry_count; i++)
        g_lf.entries[i].is_cc = 0;
      g_lf.state = LF_STATE_HUNTING;
      g_lf.hunt_idx = (g_lf.hunt_idx + 1) % g_lf.entry_count;
      g_lf.hunt_pass = 0;
      int tuned = lf_tune(opts, state, g_lf.entries[g_lf.hunt_idx].freq);
      lf_update_status_text();
      return tuned;
    }
    return 0;
  }

  if (g_lf.state == LF_STATE_CAP_HUNT_REST)
  {
    if (g_lf.entry_count <= 1)
      return 0;
    if (!g_lf.dmr_seen_on_freq && g_lf.cap_idle_rest_bursts == 0 && (now_ms - g_lf.tune_time_ms) >= 300)
    {
      int cur_snr = lf_fft_freq_snr_db(opts, g_lf.cur_tuned_freq);
      if (cur_snr >= 0 && cur_snr < 6)
      {
        int best_idx = -1;
        int best_snr = -1;
        if (g_lf.cap_hunt_unmapped_left > 0)
        {
          for (int i = 0; i < g_lf.entry_count; i++)
          {
            lf_entry_t * e = &g_lf.entries[i];
            if (e->known_ch == 0 && !lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
                lf_fft_cooldown_ok(e, now_ms))
            {
              int snr = lf_fft_freq_snr_db(opts, e->freq);
              if (snr >= 10 && snr > best_snr)
              {
                best_snr = snr;
                best_idx = i;
              }
            }
          }
          if (best_idx >= 0)
            g_lf.cap_hunt_unmapped_left--;
        }
        if (best_idx < 0)
        {
          for (int i = 0; i < g_lf.entry_count; i++)
          {
            lf_entry_t * e = &g_lf.entries[i];
            if (!lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
                lf_fft_cooldown_ok(e, now_ms))
            {
              int snr = lf_fft_freq_snr_db(opts, e->freq);
              if (snr >= 10 && snr > best_snr)
              {
                best_snr = snr;
                best_idx = i;
              }
            }
          }
        }
        if (best_idx >= 0)
        {
          int tuned = lf_tune(opts, state, g_lf.entries[best_idx].freq);
          lf_update_status_text();
          return tuned;
        }
      }
    }
    int ready = 0;
    if (g_lf.cap_idle_rest_bursts >= 1 && g_lf.cap_idle_rest_first_ms > 0)
      ready = ((now_ms - g_lf.cap_idle_rest_first_ms) >= LF_CAP_HUNT_BEACON_WAIT_MS ||
               (now_ms - g_lf.tune_time_ms) >= 15000);
    else
      ready = ((now_ms - g_lf.tune_time_ms) >= LF_CAP_HUNT_REST_MS);

    if (ready)
    {
      /* Prefer unmapped frequencies first for one pass when Cap+ rest moves, then scan all entries */
      int picked = -1;
      int from_fft = 0;
      if (g_lf.cap_hunt_unmapped_left > 0)
      {
        int best_snr = -1;
        for (int i = 0; i < g_lf.entry_count; i++)
        {
          lf_entry_t * e = &g_lf.entries[i];
          if (e->known_ch == 0 && !lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
              lf_fft_cooldown_ok(e, now_ms))
          {
            int snr = lf_fft_freq_snr_db(opts, e->freq);
            if (snr >= 7 && snr > best_snr)
            {
              best_snr = snr;
              picked = i;
              from_fft = 1;
            }
          }
        }
        if (picked < 0)
        {
          for (int step = 1; step < g_lf.entry_count; step++)
          {
            int idx = (g_lf.hunt_idx + step) % g_lf.entry_count;
            if (g_lf.entries[idx].known_ch == 0 && !lf_freq_match(g_lf.entries[idx].freq, g_lf.cur_tuned_freq))
            {
              picked = idx;
              from_fft = 0;
              break;
            }
          }
        }
        if (picked >= 0)
          g_lf.cap_hunt_unmapped_left--;
        else
          g_lf.cap_hunt_unmapped_left = 0;
      }
      if (picked < 0)
      {
        int best_snr = -1;
        for (int i = 0; i < g_lf.entry_count; i++)
        {
          lf_entry_t * e = &g_lf.entries[i];
          if (!lf_freq_match(e->freq, g_lf.cur_tuned_freq) &&
              lf_fft_cooldown_ok(e, now_ms))
          {
            int snr = lf_fft_freq_snr_db(opts, e->freq);
            if (snr >= 7 && snr > best_snr)
            {
              best_snr = snr;
              picked = i;
              from_fft = 1;
            }
          }
        }
      }
      if (picked < 0)
      {
        picked = (g_lf.hunt_idx + 1) % g_lf.entry_count;
        if (lf_freq_match(g_lf.entries[picked].freq, g_lf.cur_tuned_freq))
          picked = (picked + 1) % g_lf.entry_count;
        from_fft = 0;
      }
      if (!from_fft)
        g_lf.hunt_idx = picked;
      int tuned = lf_tune(opts, state, g_lf.entries[picked].freq);
      lf_update_status_text();
      return tuned;
    }
    return 0;
  }

  if (g_lf.state == LF_STATE_CAP_PROBING)
  {
    if (!g_lf.dmr_seen_on_freq && (now_ms - g_lf.tune_time_ms) >= 300)
    {
      int cur_snr = lf_fft_freq_snr_db(opts, g_lf.cur_tuned_freq);
      if (cur_snr >= 0 && cur_snr < 4)
        return lf_advance_cap_probe(opts, state);
    }
    long long limit = g_lf.dmr_seen_on_freq ? lf_probe_active_ms(opts) : lf_probe_dead_ms(opts);
    if ((now_ms - g_lf.tune_time_ms) >= limit)
      return lf_advance_cap_probe(opts, state);
    return 0;
  }

  if (g_lf.state == LF_STATE_CAP_CAMP_REST)
  {
    if (g_lf.entry_count <= 1)
      return 0;
    if (g_lf.last_dmr_sync_ms > 0 &&
        (now_ms - g_lf.tune_time_ms) >= LF_CAP_REST_LOST_MS &&
        (now_ms - g_lf.last_dmr_sync_ms) >= LF_CAP_REST_LOST_MS)
    {
      g_lf.cap_rest_lost_freq = g_lf.cap_rest_freq;
      g_lf.cap_rest_lost_ms = now_ms;
      return lf_begin_cap_hunt_rest(opts, state, 1);
    }
    return 0;
  }

  return 0;
}

void dmr_lcn_finder_on_burst (dsd_opts * opts, dsd_state * state, uint8_t slot, uint8_t burst_type)
{
  if (opts == NULL || opts->dmr_lcn_finder == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;

  /* 0=PI, 1=VLC, 2=TLC, 6=DATA, 7=R12D, 8=R34D, 10=R1_D, 16=VOICE */
  if (burst_type == 0 || burst_type == 1 || burst_type == 2 ||
      burst_type == 6 || burst_type == 7 || burst_type == 8 ||
      burst_type == 10 || burst_type == 16)
  {
    g_lf.cap_slot_voice_ms[slot & 1] = now_ms;
    g_lf.cap_status_seen_slot[slot & 1] = 0;
    g_lf.cap_idle_rest_bursts = 0;
    g_lf.cap_idle_rest_frames = 0;
    g_lf.cap_idle_rest_first_ms = 0;
    g_lf.cap_idle_rest_last_ms = 0;
  }
}

void dmr_lcn_finder_on_t3_syscode (dsd_opts * opts, dsd_state * state, uint16_t syscode)
{
  if (opts == NULL || opts->dmr_lcn_finder == 0 || syscode == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_XPT)
  {
    g_lf.xpt_foreign_on_freq = 1;
    return;
  }

  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.probe_syscode = syscode;
}

void dmr_lcn_finder_on_t3_cc (dsd_opts * opts, dsd_state * state, uint16_t syscode)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_XPT)
  {
    g_lf.xpt_foreign_on_freq = 1;
    return;
  }

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  if (cur_f <= 0)
    return;

  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.sys_type = LF_SYS_T3;
  if (syscode != 0)
    g_lf.probe_syscode = syscode;

  if (g_lf.state == LF_STATE_T3_PROBING || g_lf.state == LF_STATE_T3_PROBE_CC_LPCN)
  {
    if (g_lf.t3_cc_freq != 0 && !lf_freq_match(cur_f, g_lf.t3_cc_freq))
    {
      /* We landed on a CC (possibly neighbor or secondary) while probing for VC */
      if (g_lf.state == LF_STATE_T3_PROBING)
        lf_advance_t3_probe(opts, state);
      else
      {
        g_lf.state = LF_STATE_T3_CAMP_CC;
        lf_tune(opts, state, g_lf.t3_cc_freq);
      }
      return;
    }
  }

  if (g_lf.t3_cc_freq == 0 || lf_freq_match(g_lf.t3_cc_freq, cur_f))
  {
    g_lf.t3_cc_freq = cur_f;
    if (syscode != 0)
      g_lf.t3_syscode = syscode;
    trunk_set_cc_freq_if_valid(opts, state, cur_f);

    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, cur_f) ? 1 : 0;

    int cc_idx = lf_find_entry_by_freq(cur_f);
    if (cc_idx >= 0 && g_lf.entries[cc_idx].known_ch > 0)
      trunk_set_t3_cc_lpcn(g_lf.entries[cc_idx].known_ch);

    if (g_lf.state == LF_STATE_HUNTING)
    {
      if (lf_count_unmapped(0) == 0)
        lf_check_completion(opts, state);
      else
        g_lf.state = LF_STATE_T3_CAMP_CC;
      lf_update_status_text();
    }
  }
}

void dmr_lcn_finder_on_t3_chan_freq (dsd_opts * opts, dsd_state * state, uint16_t lpcn, long int freq)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;
  if (lpcn == 0 || lpcn >= 0xFFF || freq <= 0)
    return;

  long long now_ms = lf_now_ms();
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_XPT)
  {
    g_lf.xpt_foreign_on_freq = 1;
    return;
  }

  g_lf.sys_type = LF_SYS_T3;
  int idx = lf_find_entry_by_freq(freq);
  if (idx >= 0 && g_lf.entries[idx].known_ch != (int)lpcn)
    lf_confirm_t3(opts, state, idx, lpcn, "C_BCAST Chan_Freq", 1);
}

void dmr_lcn_finder_on_t3_grant (dsd_opts * opts, dsd_state * state, uint16_t lpcn, uint8_t slot,
                                 uint32_t tg, uint32_t src, uint8_t is_group, uint8_t is_10bit_tg)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;
  if (lpcn == 0 || lpcn >= 0xFFF || tg == 0)
    return;

  long long now_ms = lf_now_ms();
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_XPT)
  {
    g_lf.xpt_foreign_on_freq = 1;
    return;
  }

  g_lf.sys_type = LF_SYS_T3;
  g_lf.last_dmr_sync_ms = now_ms;

  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    lf_grant_t * g = &g_lf.grants[i];
    if (g->chan == 0 || g->is_cap_plus || g->is_xpt || g->chan == lpcn || g->is_group != is_group)
      continue;
    int tg_match = (is_10bit_tg || g->is_10bit_tg)
                     ? ((g->tg & 0x3FFU) == (tg & 0x3FFU))
                     : (g->tg == tg);
    if (tg_match)
      memset(g, 0, sizeof(*g));
  }

  lf_record_grant(lpcn, slot, tg, src, is_group, is_10bit_tg, 0, now_ms);

  if (state->trunk_chan_map[lpcn] == 0)
  {
    if (g_lf.state == LF_STATE_T3_CAMP_CC && lf_count_unmapped(1) > 0)
    {
      int cc_idx = lf_find_entry_by_freq(g_lf.t3_cc_freq);
      if (cc_idx >= 0 && g_lf.entries[cc_idx].known_ch == 0 && (slot & 1) != (state->currentslot & 1))
      {
        /* Brief wait on CC in case this grant assigns a composite call to the CC itself */
        g_lf.state = LF_STATE_T3_WAIT_COMP;
        g_lf.comp_wait_start_ms = now_ms;
        lf_update_status_text();
        return;
      }
      lf_start_t3_probe(opts, state);
    }
  }
  else if (opts->p25_trunk == 0 &&
           g_lf.state == LF_STATE_T3_CAMP_CC &&
           lf_count_unmapped(1) == 0 && lf_count_unmapped(0) > 0 &&
           (now_ms - g_lf.t3_cc_lpcn_last_try_ms) >= LF_CC_LPCN_COOLDOWN_MS)
  {
    /* All traffic freqs mapped, only CC LPCN still unknown: briefly visit active mapped VC for P_CLEAR TSCC LPCN */
    long int vc_f = state->trunk_chan_map[lpcn];
    if (vc_f > 0 && !lf_freq_match(vc_f, g_lf.t3_cc_freq))
    {
      g_lf.t3_cc_lpcn_last_try_ms = now_ms;
      g_lf.state = LF_STATE_T3_PROBE_CC_LPCN;
      lf_tune(opts, state, vc_f);
      lf_update_status_text();
    }
  }
}

void dmr_lcn_finder_on_t3_pclear (dsd_opts * opts, dsd_state * state, uint16_t tscc_lpcn,
                                  uint8_t slot, uint32_t tg, uint32_t src, uint8_t is_group)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.dmr_seen_on_freq = 1;

  if (g_lf.probe_syscode != 0 && g_lf.t3_syscode != 0 && g_lf.probe_syscode != g_lf.t3_syscode)
    return;

  if (tscc_lpcn != 0 && tscc_lpcn < 0xFFE && g_lf.t3_cc_freq != 0)
  {
    long int cur_f = trunk_get_current_freq(opts, state);
    if (cur_f <= 0)
      cur_f = g_lf.cur_tuned_freq;
    int on_cc_f = lf_freq_match(cur_f, g_lf.t3_cc_freq);
    int syscode_ok = (on_cc_f || (g_lf.probe_syscode != 0 && g_lf.t3_syscode != 0 && g_lf.probe_syscode == g_lf.t3_syscode));

    if (g_lf.pclear_pending_lpcn == tscc_lpcn)
      g_lf.pclear_pending_hits++;
    else
    {
      g_lf.pclear_pending_lpcn = tscc_lpcn;
      g_lf.pclear_pending_hits = 1;
    }

    int cc_idx = lf_find_entry_by_freq(g_lf.t3_cc_freq);
    if (cc_idx >= 0)
    {
      if (g_lf.entries[cc_idx].known_ch == 0 && (syscode_ok || g_lf.pclear_pending_hits >= 2))
        lf_confirm_t3(opts, state, cc_idx, tscc_lpcn, "P_CLEAR TSCC LPCN", 0);
      else if (g_lf.entries[cc_idx].known_ch != (int)tscc_lpcn && syscode_ok && g_lf.pclear_pending_hits >= 2)
        lf_confirm_t3(opts, state, cc_idx, tscc_lpcn, "P_CLEAR TSCC LPCN", 1);
    }
  }

  if (g_lf.state == LF_STATE_T3_PROBING && tg != 0)
    dmr_lcn_finder_on_voice_lc(opts, state, slot, tg, src, is_group, 1, 0, -1);

  if (g_lf.state == LF_STATE_T3_PROBE_CC_LPCN && g_lf.t3_cc_freq != 0)
  {
    g_lf.t3_cc_lpcn_last_try_ms = now_ms;
    g_lf.state = (lf_count_unmapped(0) == 0) ? LF_STATE_COMPLETE : LF_STATE_T3_CAMP_CC;
    lf_tune(opts, state, g_lf.t3_cc_freq);
    lf_update_status_text();
  }
}

void dmr_lcn_finder_on_voice_lc (dsd_opts * opts, dsd_state * state, uint8_t slot, uint32_t tg,
                                 uint32_t src, uint8_t is_group, uint8_t is_strong_lc,
                                 uint8_t is_cap_plus_flco, int rest_lsn)
{
  UNUSED(is_strong_lc);
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0 || tg == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  lf_expire_grants(now_ms);
  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.cap_slot_voice_ms[slot & 1] = now_ms;
  g_lf.cap_status_seen_slot[slot & 1] = 0;
  g_lf.cap_idle_rest_bursts = 0;
  g_lf.cap_idle_rest_frames = 0;
  g_lf.cap_idle_rest_first_ms = 0;
  g_lf.cap_idle_rest_last_ms = 0;

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  int entry_idx = lf_find_entry_by_freq(cur_f);
  if (entry_idx < 0)
    return;

  /* Tier III / CapMax attribution */
  if (g_lf.sys_type == LF_SYS_T3 &&
      (g_lf.state == LF_STATE_T3_PROBING ||
       g_lf.state == LF_STATE_T3_WAIT_COMP ||
       g_lf.state == LF_STATE_T3_CAMP_CC))
  {
    if (g_lf.entries[entry_idx].known_ch != 0)
      return;
    if (g_lf.state != LF_STATE_T3_PROBING && !g_lf.entries[entry_idx].is_cc)
      return;
    if (g_lf.probe_syscode != 0 && g_lf.t3_syscode != 0 && g_lf.probe_syscode != g_lf.t3_syscode)
      return;

    uint16_t match_chan = 0;
    int match_cnt = 0;
    int match_has_src = 0;
    int match_mapped = 0;
    for (int i = 0; i < LF_MAX_GRANTS; i++)
    {
      lf_grant_t * g = &g_lf.grants[i];
      if (g->chan == 0 || g->is_cap_plus || g->is_xpt)
        continue;
      if (g->slot != (slot & 1))
        continue;
      if (g->is_group != is_group)
        continue;

      int tg_ok = g->is_10bit_tg ? ((tg & 0x3FFU) == g->tg) : (tg == g->tg);
      if (!tg_ok)
        continue;

      if (g->src != 0 && src != 0 && g->src != src)
        continue;

      if (match_chan != g->chan)
      {
        match_chan = g->chan;
        match_cnt++;
        match_has_src = (g->src != 0 && src != 0 && g->src == src);
        if (state->trunk_chan_map[g->chan] != 0)
          match_mapped = 1;
      }
    }

    if (match_cnt == 1 && !match_mapped && match_chan != 0)
    {
      if (g_lf.probe_match_ch == (int)match_chan)
      {
        g_lf.probe_match_hits++;
      }
      else
      {
        g_lf.probe_match_ch = (int)match_chan;
        g_lf.probe_match_hits = 1;
        g_lf.probe_match_first_ms = now_ms;
      }

      if (g_lf.probe_match_hits >= 2 &&
          (now_ms - g_lf.probe_match_first_ms) >= LF_CONFIRM_MIN_SPAN_MS)
      {
        lf_confirm_t3(opts, state, entry_idx, match_chan, match_has_src ? "Grant+Voice(TG+SRC)" : "Grant+Voice(TG)", 0);
        if (g_lf.state == LF_STATE_T3_PROBING && g_lf.t3_cc_freq != 0)
        {
          g_lf.state = (lf_count_unmapped(0) == 0) ? LF_STATE_COMPLETE : LF_STATE_T3_CAMP_CC;
          lf_tune(opts, state, g_lf.t3_cc_freq);
        }
        else if (g_lf.state == LF_STATE_T3_WAIT_COMP)
        {
          g_lf.state = (lf_count_unmapped(0) == 0) ? LF_STATE_COMPLETE : LF_STATE_T3_CAMP_CC;
        }
        lf_update_status_text();
      }
    }
    return;
  }

  /* Cap+ active voice attribution */
  if (g_lf.sys_type == LF_SYS_CAP_PLUS &&
      (g_lf.state == LF_STATE_CAP_PROBING || g_lf.state == LF_STATE_CAP_HUNT_REST ||
       g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST))
  {
    if (g_lf.entries[entry_idx].known_ch != 0)
      return;
    if (!is_cap_plus_flco &&
        (g_lf.cap_last_status_on_freq_ms == 0 || (now_ms - g_lf.cap_last_status_on_freq_ms) > 1500))
      return;

    int have_local_status = (g_lf.cap_last_status_on_freq_ms != 0 &&
                             (now_ms - g_lf.cap_last_status_on_freq_ms) <= 800);
    uint8_t oslot = (uint8_t)((slot & 1) ^ 1);
    int both_slots_voice = (g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) <= LF_CAP_BOTH_VOICE_MS &&
                            g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) <= LF_CAP_BOTH_VOICE_MS);
    int rest_pair = (rest_lsn > 0 && rest_lsn <= 16) ? (((rest_lsn - 1) & ~1) + 1) : 0;

    int match_pair = 0;
    int match_cnt = 0;
    int match_mapped = 0;
    for (int i = 0; i < LF_MAX_GRANTS; i++)
    {
      lf_grant_t * g = &g_lf.grants[i];
      if (!g->is_cap_plus || g->chan < 1 || g->chan > 16)
        continue;
      if (((g->chan - 1) & 1) != (slot & 1))
        continue;
      if (g->is_group != is_group)
        continue;
      if (is_cap_plus_flco && rest_lsn > 0 && g->chan == (uint16_t)rest_lsn)
        continue;
      int pair = ((g->chan - 1) & ~1) + 1;
      if (is_cap_plus_flco && both_slots_voice && rest_pair > 0 && pair == rest_pair)
        continue;
      int other_lsn = pair + (int)oslot;
      if (have_local_status && g_lf.cap_status_seen_slot[oslot] && g_lf.cap_last_busy[other_lsn - 1])
        continue;

      if (g->is_group ? (tg > 255 || tg != g->tg) : (tg > 65535 || tg != g->tg))
        continue;

      if (match_pair != pair)
      {
        match_pair = pair;
        match_cnt++;
        if (state->trunk_chan_map[g->chan] != 0)
          match_mapped = 1;
      }
    }

    if (match_cnt == 1 && !match_mapped && match_pair > 0)
    {
      if (g_lf.probe_match_ch == match_pair)
      {
        g_lf.probe_match_hits++;
      }
      else
      {
        g_lf.probe_match_ch = match_pair;
        g_lf.probe_match_hits = 1;
        g_lf.probe_match_first_ms = now_ms;
      }

      if (g_lf.probe_match_hits >= 2 &&
          (now_ms - g_lf.probe_match_first_ms) >= LF_CONFIRM_MIN_SPAN_MS)
      {
        lf_confirm_cap_plus(opts, state, entry_idx, match_pair, "Cap+ Status+Voice", 0);
        if (lf_count_unmapped(0) == 0)
          lf_check_completion(opts, state);
        else if (g_lf.cap_rest_freq != 0)
        {
          g_lf.state = LF_STATE_CAP_CAMP_REST;
          lf_tune(opts, state, g_lf.cap_rest_freq);
        }
        else
        {
          lf_begin_cap_hunt_rest(opts, state, 1);
        }
        lf_update_status_text();
      }
    }
    return;
  }

  /* Hytera XPT active voice attribution */
  if (g_lf.sys_type == LF_SYS_XPT &&
      (g_lf.state == LF_STATE_CAP_PROBING || g_lf.state == LF_STATE_CAP_HUNT_REST ||
       g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST))
  {
    if (g_lf.entries[entry_idx].known_ch != 0)
      return;
    if (is_cap_plus_flco)
    {
      g_lf.xpt_foreign_on_freq = 1;
      return;
    }
    if (g_lf.xpt_foreign_on_freq)
      return;

    int have_local_status = (g_lf.cap_last_status_on_freq_ms != 0 &&
                             (now_ms - g_lf.cap_last_status_on_freq_ms) <= 800);
    uint8_t oslot = (uint8_t)((slot & 1) ^ 1);
    int both_slots_voice = (g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) <= LF_CAP_BOTH_VOICE_MS &&
                            g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) <= LF_CAP_BOTH_VOICE_MS);

    int match_lcn = 0;
    int match_cnt = 0;
    int match_mapped = 0;
    uint8_t match_is_hash = 0;
    uint8_t match_has_src = 0;
    for (int i = 0; i < LF_MAX_GRANTS; i++)
    {
      lf_grant_t * g = &g_lf.grants[i];
      if (!g->is_xpt || g->chan < 1 || g->chan > 8)
        continue;
      if (g->slot != (slot & 1))
        continue;
      if (g->is_group != is_group)
        continue;
      int lcn = (int)g->chan;
      if (both_slots_voice && g_lf.xpt_cur_free_lcn > 0 && lcn == g_lf.xpt_cur_free_lcn && g_lf.xpt_sig_on_freq)
        continue;
      int other_lsn_idx = (lcn - 1) * 2 + (int)oslot;
      if (have_local_status && g_lf.cap_status_seen_slot[oslot] && g_lf.cap_last_busy[other_lsn_idx])
        continue;

      if (g->is_xpt_hash)
      {
        if (is_group || !g_lf.xpt_sig_on_freq)
          continue;
        if (lf_xpt_priv_hash(tg) != (uint8_t)(g->tg & 0xFFU))
          continue;
      }
      else if (g->is_group)
      {
        uint32_t t16 = tg & 0xFFFFU;
        if (t16 > 255 || t16 != g->tg)
          continue;
        if (g->src != 0 && src != 0 && (g->src & 0xFFFFU) != (src & 0xFFFFU))
          continue;
      }
      else
      {
        if ((tg & 0xFFFFU) != (g->tg & 0xFFFFU))
          continue;
        if (g->src != 0 && src != 0 && (g->src & 0xFFFFU) != (src & 0xFFFFU))
          continue;
      }

      if (match_lcn != lcn)
      {
        match_lcn = lcn;
        match_cnt++;
        match_is_hash = g->is_xpt_hash;
        match_has_src = (g->src != 0 && src != 0 && (g->src & 0xFFFFU) == (src & 0xFFFFU));
        if (state->trunk_chan_map[lcn] != 0)
          match_mapped = 1;
      }
    }

    if (match_cnt == 1 && !match_mapped && match_lcn > 0)
    {
      if (g_lf.probe_match_ch == match_lcn)
      {
        g_lf.probe_match_hits++;
      }
      else
      {
        g_lf.probe_match_ch = match_lcn;
        g_lf.probe_match_hits = 1;
        g_lf.probe_match_first_ms = now_ms;
      }

      int confirmed = 0;
      if (g_lf.xpt_sig_on_freq)
        confirmed = (g_lf.probe_match_hits >= 2 && (now_ms - g_lf.probe_match_first_ms) >= LF_CONFIRM_MIN_SPAN_MS);
      else if (!match_is_hash)
        confirmed = (g_lf.probe_match_hits >= 3 && (now_ms - g_lf.probe_match_first_ms) >= 400);

      if (confirmed)
      {
        const char * reason = match_has_src ? "XPT Alert+Voice" :
                              (match_is_hash ? "XPT Status+Voice(Hash)" : "XPT Status+Voice");
        lf_confirm_xpt(opts, state, entry_idx, match_lcn, reason, 0);
        if (lf_count_unmapped(0) == 0)
        {
          lf_check_completion(opts, state);
        }
        else if (g_lf.cap_rest_freq != 0)
        {
          g_lf.state = LF_STATE_CAP_CAMP_REST;
          lf_tune(opts, state, g_lf.cap_rest_freq);
        }
        else if (g_lf.xpt_probe_return_freq != 0 &&
                 !lf_freq_match(g_lf.xpt_probe_return_freq, g_lf.entries[entry_idx].freq))
        {
          long int ret_f = g_lf.xpt_probe_return_freq;
          g_lf.xpt_probe_return_freq = 0;
          g_lf.state = LF_STATE_CAP_HUNT_REST;
          g_lf.hunt_pass = 1;
          int ridx = lf_find_entry_by_freq(ret_f);
          if (ridx >= 0)
            g_lf.hunt_idx = ridx;
          lf_tune(opts, state, ret_f);
        }
        else
        {
          lf_begin_cap_hunt_rest(opts, state, 1);
        }
        lf_update_status_text();
      }
    }
  }
}

void dmr_lcn_finder_on_cap_status (dsd_opts * opts, dsd_state * state, uint8_t rest_lsn,
                                   const uint8_t ch[16], const uint16_t g_tg[16],
                                   const uint8_t pch[16], const uint16_t p_tg[16])
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_XPT)
  {
    g_lf.xpt_foreign_on_freq = 1;
    return;
  }

  g_lf.sys_type = LF_SYS_CAP_PLUS;
  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.cap_status_seen_slot[state->currentslot & 1] = 1;
  g_lf.cap_last_status_on_freq_ms = now_ms;
  if (rest_lsn > 0 && rest_lsn <= 16)
    g_lf.cap_cur_rest_lsn = rest_lsn;

  for (int i = 0; i < LF_MAX_GRANTS; i++)
  {
    if (g_lf.grants[i].is_cap_plus)
      memset(&g_lf.grants[i], 0, sizeof(g_lf.grants[i]));
  }

  int has_unmapped_active = 0;
  int site_busy = 0;
  for (int i = 0; i < 16; i++)
  {
    int lsn = i + 1;
    uint8_t busy = (ch[i] == 1 || pch[i] == 1) ? 1 : 0;
    g_lf.cap_last_busy[i] = busy;
    if (busy)
      site_busy = 1;
    if (ch[i] == 1 && g_tg[i] != 0)
    {
      lf_record_grant((uint16_t)lsn, (uint8_t)(i & 1), g_tg[i], 0, 1, 0, 1, now_ms);
      if (state->trunk_chan_map[lsn] == 0)
        has_unmapped_active = 1;
    }
    else if (pch[i] == 1 && p_tg[i] != 0)
    {
      lf_record_grant((uint16_t)lsn, (uint8_t)(i & 1), p_tg[i], 0, 0, 0, 1, now_ms);
      if (state->trunk_chan_map[lsn] == 0)
        has_unmapped_active = 1;
    }
  }

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  int entry_idx = lf_find_entry_by_freq(cur_f);

  /* Idle Rest Channel Beacon check: require all LSNs idle, no recent voice/data here,
   * and either >=2 periodic beacons separated by >=1s or continuous idle rest frames >=8s */
  int recent_voice = ((g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) < LF_CAP_VOICE_IDLE_CLEAR_MS) ||
                      (g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) < LF_CAP_VOICE_IDLE_CLEAR_MS));
  if (site_busy || recent_voice)
  {
    g_lf.cap_idle_rest_bursts = 0;
    g_lf.cap_idle_rest_frames = 0;
    g_lf.cap_idle_rest_first_ms = 0;
    g_lf.cap_idle_rest_last_ms = 0;
  }
  else if (entry_idx >= 0 && rest_lsn >= 1 && rest_lsn <= 16)
  {
    int lsn1 = ((rest_lsn - 1) & ~1) + 1;
    if (g_lf.cap_idle_rest_lsn != lsn1 || g_lf.cap_idle_rest_bursts == 0)
    {
      g_lf.cap_idle_rest_lsn = lsn1;
      g_lf.cap_idle_rest_bursts = 1;
      g_lf.cap_idle_rest_frames = 1;
      g_lf.cap_idle_rest_first_ms = now_ms;
      g_lf.cap_idle_rest_last_ms = now_ms;
    }
    else
    {
      g_lf.cap_idle_rest_frames++;
      if ((now_ms - g_lf.cap_idle_rest_last_ms) >= LF_CAP_BEACON_GAP_MS)
        g_lf.cap_idle_rest_bursts++;
      g_lf.cap_idle_rest_last_ms = now_ms;
    }

    if (g_lf.cap_idle_rest_bursts >= 2 ||
        (g_lf.cap_idle_rest_frames >= 16 && g_lf.cap_idle_rest_first_ms > 0 &&
         (now_ms - g_lf.cap_idle_rest_first_ms) >= LF_CAP_CONT_REST_MS))
    {
      g_lf.cap_rest_freq = cur_f;
      state->p25_cc_freq = cur_f;
      if (g_lf.entries[entry_idx].known_ch != lsn1 ||
          !g_lf.entries[entry_idx].is_cap_plus_pair ||
          g_lf.entries[entry_idx].known_ch2 != (lsn1 + 1))
      {
        const char * reason = (g_lf.cap_idle_rest_bursts >= 2) ? "Idle Rest Beacon" : "Idle Rest Continuous";
        lf_confirm_cap_plus(opts, state, entry_idx, lsn1, reason, 1);
      }
    }
  }

  int cur_unmapped_voice = (entry_idx >= 0 && g_lf.entries[entry_idx].known_ch == 0 &&
                            ((g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) <= LF_CAP_BOTH_VOICE_MS) ||
                             (g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) <= LF_CAP_BOTH_VOICE_MS)));

  long int mapped_rest_f = (rest_lsn >= 1 && rest_lsn <= 16) ? state->trunk_chan_map[rest_lsn] : 0;
  int rest_lost_cooldown = (mapped_rest_f != 0 && g_lf.cap_rest_lost_freq != 0 &&
                            lf_freq_match(mapped_rest_f, g_lf.cap_rest_lost_freq) &&
                            (now_ms - g_lf.cap_rest_lost_ms) < LF_CAP_REST_LOST_COOLDOWN_MS &&
                            !lf_freq_match(mapped_rest_f, cur_f));
  int rest_mapped_usable = (mapped_rest_f != 0 && !rest_lost_cooldown);

  if (rest_lsn >= 1 && rest_lsn <= 16 && rest_mapped_usable)
  {
    g_lf.cap_rest_freq = mapped_rest_f;
    state->p25_cc_freq = g_lf.cap_rest_freq;
    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, g_lf.cap_rest_freq) ? 1 : 0;

    if (lf_count_unmapped(0) == 0)
    {
      lf_check_completion(opts, state);
      return;
    }

    if (cur_unmapped_voice)
      return;

    if (has_unmapped_active &&
        (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST || g_lf.state == LF_STATE_CAP_HUNT_REST))
    {
      lf_start_cap_probe(opts, state);
      return;
    }

    if (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_HUNT_REST || g_lf.state == LF_STATE_CAP_CAMP_REST)
    {
      g_lf.state = LF_STATE_CAP_CAMP_REST;
      if (!lf_freq_match(cur_f, g_lf.cap_rest_freq))
        lf_tune(opts, state, g_lf.cap_rest_freq);
      lf_update_status_text();
    }
  }
  else if (rest_lsn >= 1 && rest_lsn <= 16 && !rest_mapped_usable)
  {
    if ((g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST) && !cur_unmapped_voice)
      lf_begin_cap_hunt_rest(opts, state, 1);
  }
}

void dmr_lcn_finder_on_cap_rest (dsd_opts * opts, dsd_state * state, int rest_lsn)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0 || rest_lsn < 1 || rest_lsn > 16)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_T3)
    return;
  if (g_lf.sys_type == LF_SYS_XPT)
  {
    g_lf.xpt_foreign_on_freq = 1;
    return;
  }

  g_lf.sys_type = LF_SYS_CAP_PLUS;
  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.cap_cur_rest_lsn = rest_lsn;

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  long int mapped_rest_f = state->trunk_chan_map[rest_lsn];
  int rest_lost_cooldown = (mapped_rest_f != 0 && g_lf.cap_rest_lost_freq != 0 &&
                            lf_freq_match(mapped_rest_f, g_lf.cap_rest_lost_freq) &&
                            (now_ms - g_lf.cap_rest_lost_ms) < LF_CAP_REST_LOST_COOLDOWN_MS &&
                            !lf_freq_match(mapped_rest_f, cur_f));

  if (mapped_rest_f != 0 && !rest_lost_cooldown)
  {
    g_lf.cap_rest_freq = mapped_rest_f;
    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, g_lf.cap_rest_freq) ? 1 : 0;
    if (g_lf.state == LF_STATE_CAP_CAMP_REST && !lf_freq_match(cur_f, g_lf.cap_rest_freq))
    {
      int cur_idx = lf_find_entry_by_freq(cur_f);
      if (cur_idx >= 0 && g_lf.entries[cur_idx].known_ch != 0)
      {
        lf_tune(opts, state, g_lf.cap_rest_freq);
        lf_update_status_text();
      }
    }
  }
  else if (g_lf.state == LF_STATE_CAP_CAMP_REST)
  {
    lf_begin_cap_hunt_rest(opts, state, 1);
  }
}

void dmr_lcn_finder_on_xpt_status (dsd_opts * opts, dsd_state * state, uint8_t xpt_seq,
                                   uint8_t xpt_free, const uint8_t xpt_ch[6], const uint8_t xpt_tg[6])
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0 || xpt_seq > 2)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_T3 || g_lf.sys_type == LF_SYS_CAP_PLUS)
    return;

  lf_expire_grants(now_ms);
  g_lf.sys_type = LF_SYS_XPT;
  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.xpt_sig_on_freq = 1;
  g_lf.cap_status_seen_slot[state->currentslot & 1] = 1;
  g_lf.cap_last_status_on_freq_ms = now_ms;
  g_lf.xpt_bank_ts_ms[xpt_seq] = now_ms;

  int free_lcn = (xpt_free >= 1 && xpt_free <= 8) ? (int)xpt_free : 0;
  if (free_lcn > 0)
    g_lf.xpt_cur_free_lcn = free_lcn;

  int base_idx = (int)xpt_seq * 6;
  int count = (base_idx + 6 <= 16) ? 6 : (16 - base_idx);
  for (int i = 0; i < count; i++)
  {
    int idx = base_idx + i;
    int lsn = idx + 1;
    int lcn = (lsn + 1) / 2;
    uint8_t s = (uint8_t)(idx & 1);
    uint8_t st = xpt_ch[i];
    uint8_t tg = xpt_tg[i];
    int is_null = (st == 3 && tg == 0);
    int is_busy = (!is_null && (tg != 0 || st == 2 || st == 1));

    g_lf.xpt_lsn_null[idx] = is_null ? 1 : 0;
    g_lf.cap_last_busy[idx] = is_busy ? 1 : 0;

    if (!is_busy)
    {
      for (int k = 0; k < LF_MAX_GRANTS; k++)
      {
        if (g_lf.grants[k].is_xpt && g_lf.grants[k].chan == (uint16_t)lcn && g_lf.grants[k].slot == s)
          memset(&g_lf.grants[k], 0, sizeof(g_lf.grants[k]));
      }
    }
    else if (st == 3 && tg != 0)
    {
      lf_record_xpt_grant((uint16_t)lcn, s, (uint32_t)tg, 0, 1, 0, now_ms);
    }
    else if (st == 2 && tg != 0)
    {
      lf_record_xpt_grant((uint16_t)lcn, s, (uint32_t)tg, 0, 0, 1, now_ms);
    }
  }

  int site_busy = 0;
  for (int k = 0; k < 16; k++)
  {
    int bank = k / 6;
    if (g_lf.xpt_bank_ts_ms[bank] > 0 && (now_ms - g_lf.xpt_bank_ts_ms[bank]) <= LF_XPT_GRANT_TTL_MS &&
        g_lf.cap_last_busy[k])
    {
      site_busy = 1;
      break;
    }
  }

  int has_unmapped_active = 0;
  for (int k = 0; k < LF_MAX_GRANTS; k++)
  {
    if (g_lf.grants[k].is_xpt && g_lf.grants[k].chan >= 1 && g_lf.grants[k].chan <= 8 &&
        state->trunk_chan_map[g_lf.grants[k].chan] == 0)
    {
      has_unmapped_active = 1;
      break;
    }
  }

  int free_confirmed_idle = 0;
  if (free_lcn >= 1 && free_lcn <= 8)
  {
    int free_lsn1 = free_lcn * 2 - 1;
    int free_bank = (free_lsn1 - 1) / 6;
    if (g_lf.xpt_bank_ts_ms[free_bank] > 0 &&
        (now_ms - g_lf.xpt_bank_ts_ms[free_bank]) <= LF_XPT_GRANT_TTL_MS &&
        !g_lf.cap_last_busy[free_lsn1 - 1] && !g_lf.cap_last_busy[free_lsn1] &&
        !g_lf.xpt_lsn_null[free_lsn1 - 1] && !g_lf.xpt_lsn_null[free_lsn1])
    {
      free_confirmed_idle = 1;
    }
  }

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  int entry_idx = lf_find_entry_by_freq(cur_f);

  /* Idle Free Repeater Beacon check */
  int recent_voice = ((g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) < LF_CAP_VOICE_IDLE_CLEAR_MS) ||
                      (g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) < LF_CAP_VOICE_IDLE_CLEAR_MS));
  if (site_busy || recent_voice)
  {
    g_lf.cap_idle_rest_bursts = 0;
    g_lf.cap_idle_rest_frames = 0;
    g_lf.cap_idle_rest_first_ms = 0;
    g_lf.cap_idle_rest_last_ms = 0;
  }
  else if (entry_idx >= 0 && free_confirmed_idle)
  {
    if (g_lf.cap_idle_rest_lsn != free_lcn || g_lf.cap_idle_rest_bursts == 0)
    {
      g_lf.cap_idle_rest_lsn = free_lcn;
      g_lf.cap_idle_rest_bursts = 1;
      g_lf.cap_idle_rest_frames = 1;
      g_lf.cap_idle_rest_first_ms = now_ms;
      g_lf.cap_idle_rest_last_ms = now_ms;
    }
    else
    {
      g_lf.cap_idle_rest_frames++;
      if ((now_ms - g_lf.cap_idle_rest_last_ms) >= LF_CAP_BEACON_GAP_MS)
        g_lf.cap_idle_rest_bursts++;
      g_lf.cap_idle_rest_last_ms = now_ms;
    }

    if ((g_lf.cap_idle_rest_bursts >= 2 && g_lf.cap_idle_rest_first_ms > 0 &&
         (now_ms - g_lf.cap_idle_rest_first_ms) >= 4000) ||
        (g_lf.cap_idle_rest_frames >= 16 && g_lf.cap_idle_rest_first_ms > 0 &&
         (now_ms - g_lf.cap_idle_rest_first_ms) >= LF_CAP_CONT_REST_MS))
    {
      long int other_f = state->trunk_chan_map[free_lcn];
      int other_active = (other_f != 0 && !lf_freq_match(other_f, cur_f) &&
                          lf_fft_freq_snr_db(opts, other_f) >= 7);
      if (!other_active)
      {
        g_lf.cap_rest_freq = cur_f;
        state->p25_cc_freq = cur_f;
        g_lf.xpt_probe_return_freq = 0;
        if (g_lf.entries[entry_idx].known_ch != free_lcn ||
            g_lf.entries[entry_idx].is_cap_plus_pair)
        {
          const char * reason = (g_lf.cap_idle_rest_bursts >= 2) ? "Idle Free Beacon" : "Idle Free Continuous";
          lf_confirm_xpt(opts, state, entry_idx, free_lcn, reason, 1);
        }
      }
    }
  }

  int cur_unmapped_voice = (entry_idx >= 0 && g_lf.entries[entry_idx].known_ch == 0 &&
                            ((g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) <= LF_CAP_BOTH_VOICE_MS) ||
                             (g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) <= LF_CAP_BOTH_VOICE_MS)));

  long int mapped_rest_f = (free_lcn >= 1 && free_lcn <= 8) ? state->trunk_chan_map[free_lcn] : 0;
  int rest_lost_cooldown = (mapped_rest_f != 0 && g_lf.cap_rest_lost_freq != 0 &&
                            lf_freq_match(mapped_rest_f, g_lf.cap_rest_lost_freq) &&
                            (now_ms - g_lf.cap_rest_lost_ms) < LF_CAP_REST_LOST_COOLDOWN_MS &&
                            !lf_freq_match(mapped_rest_f, cur_f));
  int rest_mapped_usable = (mapped_rest_f != 0 && !rest_lost_cooldown);

  if (free_lcn > 0 && rest_mapped_usable)
  {
    g_lf.cap_rest_freq = mapped_rest_f;
    state->p25_cc_freq = g_lf.cap_rest_freq;
    g_lf.xpt_probe_return_freq = 0;
    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, g_lf.cap_rest_freq) ? 1 : 0;

    if (lf_count_unmapped(0) == 0)
    {
      lf_check_completion(opts, state);
      return;
    }

    if (cur_unmapped_voice)
      return;

    if (has_unmapped_active &&
        (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST || g_lf.state == LF_STATE_CAP_HUNT_REST))
    {
      g_lf.xpt_probe_return_freq = 0;
      lf_start_cap_probe(opts, state);
      return;
    }

    if (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_HUNT_REST || g_lf.state == LF_STATE_CAP_CAMP_REST)
    {
      g_lf.state = LF_STATE_CAP_CAMP_REST;
      if (!lf_freq_match(cur_f, g_lf.cap_rest_freq))
        lf_tune(opts, state, g_lf.cap_rest_freq);
      lf_update_status_text();
    }
  }
  else
  {
    int probed = 0;
    if (has_unmapped_active && !cur_unmapped_voice &&
        g_lf.cap_status_seen_slot[0] && g_lf.cap_status_seen_slot[1] &&
        (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_HUNT_REST || g_lf.state == LF_STATE_CAP_CAMP_REST))
    {
      g_lf.xpt_probe_return_freq = cur_f;
      probed = lf_start_cap_probe(opts, state);
      if (!probed)
        g_lf.xpt_probe_return_freq = 0;
    }
    if (!probed && free_lcn > 0 && !cur_unmapped_voice)
    {
      if (g_lf.state == LF_STATE_HUNTING && entry_idx >= 0 && g_lf.entries[entry_idx].known_ch == 0)
      {
        g_lf.state = LF_STATE_CAP_HUNT_REST;
        g_lf.hunt_idx = entry_idx;
        g_lf.hunt_pass = 1;
        g_lf.cap_hunt_unmapped_left = lf_count_unmapped(0);
        lf_update_status_text();
      }
      else if (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST)
      {
        lf_begin_cap_hunt_rest(opts, state, 1);
      }
    }
  }
}

void dmr_lcn_finder_on_xpt_free (dsd_opts * opts, dsd_state * state, int free_lcn)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_T3 || g_lf.sys_type == LF_SYS_CAP_PLUS)
    return;

  g_lf.sys_type = LF_SYS_XPT;
  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.xpt_sig_on_freq = 1;

  if (free_lcn < 1 || free_lcn > 8)
    return;

  g_lf.xpt_cur_free_lcn = free_lcn;

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  int entry_idx = lf_find_entry_by_freq(cur_f);
  int cur_unmapped_voice = (entry_idx >= 0 && g_lf.entries[entry_idx].known_ch == 0 &&
                            ((g_lf.cap_slot_voice_ms[0] > 0 && (now_ms - g_lf.cap_slot_voice_ms[0]) <= LF_CAP_BOTH_VOICE_MS) ||
                             (g_lf.cap_slot_voice_ms[1] > 0 && (now_ms - g_lf.cap_slot_voice_ms[1]) <= LF_CAP_BOTH_VOICE_MS)));

  long int mapped_rest_f = state->trunk_chan_map[free_lcn];
  int rest_lost_cooldown = (mapped_rest_f != 0 && g_lf.cap_rest_lost_freq != 0 &&
                            lf_freq_match(mapped_rest_f, g_lf.cap_rest_lost_freq) &&
                            (now_ms - g_lf.cap_rest_lost_ms) < LF_CAP_REST_LOST_COOLDOWN_MS &&
                            !lf_freq_match(mapped_rest_f, cur_f));

  if (mapped_rest_f != 0 && !rest_lost_cooldown)
  {
    g_lf.cap_rest_freq = mapped_rest_f;
    state->p25_cc_freq = g_lf.cap_rest_freq;
    g_lf.xpt_probe_return_freq = 0;
    for (int i = 0; i < g_lf.entry_count; i++)
      g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, g_lf.cap_rest_freq) ? 1 : 0;
    if (!cur_unmapped_voice &&
        (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_HUNT_REST))
    {
      g_lf.state = LF_STATE_CAP_CAMP_REST;
      if (!lf_freq_match(cur_f, g_lf.cap_rest_freq))
        lf_tune(opts, state, g_lf.cap_rest_freq);
      lf_update_status_text();
    }
    else if (g_lf.state == LF_STATE_CAP_CAMP_REST && !lf_freq_match(cur_f, g_lf.cap_rest_freq))
    {
      if (entry_idx >= 0 && g_lf.entries[entry_idx].known_ch != 0)
      {
        lf_tune(opts, state, g_lf.cap_rest_freq);
        lf_update_status_text();
      }
    }
  }
  else if (!cur_unmapped_voice)
  {
    if (g_lf.state == LF_STATE_HUNTING && entry_idx >= 0 && g_lf.entries[entry_idx].known_ch == 0)
    {
      g_lf.state = LF_STATE_CAP_HUNT_REST;
      g_lf.hunt_idx = entry_idx;
      g_lf.hunt_pass = 1;
      g_lf.cap_hunt_unmapped_left = lf_count_unmapped(0);
      lf_update_status_text();
    }
    else if (g_lf.state == LF_STATE_HUNTING || g_lf.state == LF_STATE_CAP_CAMP_REST)
    {
      lf_begin_cap_hunt_rest(opts, state, 1);
    }
  }
}

void dmr_lcn_finder_on_xpt_call_alert (dsd_opts * opts, dsd_state * state, uint8_t slot,
                                       uint8_t xpt_int, uint8_t xpt_free, uint8_t xpt_hand,
                                       uint8_t is_group, uint32_t target, uint32_t source)
{
  if (opts == NULL || state == NULL || opts->dmr_lcn_finder == 0)
    return;

  long long now_ms = lf_now_ms();
  lf_sync_external_freq(opts, state, now_ms);
  if (!lf_is_settled(opts, now_ms))
    return;

  if (g_lf.sys_type == LF_SYS_T3 || g_lf.sys_type == LF_SYS_CAP_PLUS)
    return;

  g_lf.sys_type = LF_SYS_XPT;
  g_lf.dmr_seen_on_freq = 1;
  g_lf.last_dmr_sync_ms = now_ms;
  g_lf.xpt_sig_on_freq = 1;

  if (xpt_hand == 0 && xpt_int >= 1 && xpt_int <= 8 && target != 0)
  {
    uint8_t s = (uint8_t)(slot & 1);
    lf_record_xpt_grant((uint16_t)xpt_int, s, target, source, is_group, 0, now_ms);
    g_lf.cap_slot_voice_ms[s] = now_ms;
    g_lf.cap_idle_rest_bursts = 0;
    g_lf.cap_idle_rest_frames = 0;
    g_lf.cap_idle_rest_first_ms = 0;
    g_lf.cap_idle_rest_last_ms = 0;
  }

  long int cur_f = trunk_get_current_freq(opts, state);
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;
  int entry_idx = lf_find_entry_by_freq(cur_f);

  if (xpt_free >= 1 && xpt_free <= 8)
  {
    g_lf.xpt_cur_free_lcn = (int)xpt_free;
    long int mapped_rest_f = state->trunk_chan_map[xpt_free];
    int rest_lost_cooldown = (mapped_rest_f != 0 && g_lf.cap_rest_lost_freq != 0 &&
                              lf_freq_match(mapped_rest_f, g_lf.cap_rest_lost_freq) &&
                              (now_ms - g_lf.cap_rest_lost_ms) < LF_CAP_REST_LOST_COOLDOWN_MS &&
                              !lf_freq_match(mapped_rest_f, cur_f));
    if (mapped_rest_f != 0 && !rest_lost_cooldown)
    {
      g_lf.cap_rest_freq = mapped_rest_f;
      state->p25_cc_freq = g_lf.cap_rest_freq;
      g_lf.xpt_probe_return_freq = 0;
      for (int i = 0; i < g_lf.entry_count; i++)
        g_lf.entries[i].is_cc = lf_freq_match(g_lf.entries[i].freq, g_lf.cap_rest_freq) ? 1 : 0;
    }
  }

  if (xpt_hand == 0 && xpt_int >= 1 && xpt_int <= 8 && state->trunk_chan_map[xpt_int] == 0)
  {
    if (entry_idx >= 0 && g_lf.entries[entry_idx].known_ch != 0 && g_lf.state == LF_STATE_CAP_CAMP_REST)
      lf_start_cap_probe(opts, state);
  }
}

void dmr_lcn_finder_print_status_bar (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || opts->dmr_lcn_finder == 0)
    return;

  lf_update_status_text();
  const char * sys_str = (g_lf.sys_type == LF_SYS_T3) ? "TIII" :
                         (g_lf.sys_type == LF_SYS_CAP_PLUS) ? "Cap+" :
                         (g_lf.sys_type == LF_SYS_XPT) ? "XPT" : "Auto";
  int mapped = lf_count_mapped(0);

  attron(COLOR_PAIR(4));
  printw("| LCN Finder [%s]: %d/%d Mapped - %s\n",
         sys_str, mapped, g_lf.entry_count, g_lf.status_text);

  if (g_lf.entry_count <= 0)
    return;

  int spy_offline = 0;
#ifdef USE_RTLSDR
  int spy_enabled = 0;
  if (opts->audio_in_type == 3 && opts->spyserver_enabled == 1)
  {
    spy_enabled = 1;
    if (spyserver_get_error(NULL, 0, NULL, NULL) != 0)
      spy_offline = 1;
  }
#endif

  const char * ch_lbl = (g_lf.sys_type == LF_SYS_CAP_PLUS) ? "LSN" :
                        (g_lf.sys_type == LF_SYS_XPT) ? "LCN" :
                        (g_lf.sys_type == LF_SYS_T3) ? "LPCN" : "Ch";
  const char * cc_tag = (g_lf.sys_type == LF_SYS_XPT) ? " [Free]" :
                        (g_lf.sys_type == LF_SYS_CAP_PLUS) ? " [Rest]" : " [CC]";

  long int cur_f = (state != NULL) ? trunk_get_current_freq(opts, state) : 0;
  if (cur_f <= 0)
    cur_f = g_lf.cur_tuned_freq;

  for (int i = 0; i < g_lf.entry_count; i++)
  {
    lf_entry_t * e = &g_lf.entries[i];
    int is_cur = (!spy_offline && cur_f > 0 && lf_freq_match(e->freq, cur_f));
    int is_oor = lf_freq_is_oor(opts, e->freq);
    int fft_snr = is_oor ? -1 : lf_fft_disp_snr_db(opts, e->freq);
#ifdef USE_RTLSDR
    if (fft_snr < 0 && spy_enabled && !spy_offline && !is_oor && spyserver_fft_retuning())
      fft_snr = 0;
#endif
    int is_dim = (e->known_ch <= 0);
    char ch_buf[24];
    const char * role_tag = e->is_cc ? cc_tag : "";

    if (e->known_ch > 0)
    {
      if (e->is_cap_plus_pair && e->known_ch2 == e->known_ch + 1)
        snprintf(ch_buf, sizeof(ch_buf), "%d/%d", e->known_ch, e->known_ch2);
      else
        snprintf(ch_buf, sizeof(ch_buf), "%d", e->known_ch);
    }
    else
    {
      snprintf(ch_buf, sizeof(ch_buf), "-");
    }

    attroff(A_DIM);
    attron(COLOR_PAIR(4));
    printw("|");
    if (is_dim)
      attron(COLOR_PAIR(4) | A_DIM);
    else
      attron(COLOR_PAIR(4));
    printw("  %c", is_cur ? '>' : ' ');

    if (is_oor)
    {
      printw("%10.6f MHz ", (double)e->freq / 1000000.0);
      attroff(COLOR_PAIR(4));
      attron(is_dim ? (COLOR_PAIR(2) | A_DIM) : COLOR_PAIR(2));
      printw("(OOR)");
      attroff(COLOR_PAIR(2));
      attron(is_dim ? (COLOR_PAIR(4) | A_DIM) : COLOR_PAIR(4));
      printw(";  %s: %s%s\n", ch_lbl, ch_buf, role_tag);
    }
    else if (fft_snr >= 0)
    {
      int disp_snr = (fft_snr >= 7 || (is_cur && state != NULL && state->carrier == 1)) ? fft_snr : 0;
      char snr_col[16];
      snprintf(snr_col, sizeof(snr_col), "(%ddB);", disp_snr);
      printw("%10.6f MHz %-7s %s: %s%s\n",
             (double)e->freq / 1000000.0, snr_col, ch_lbl, ch_buf, role_tag);
    }
    else
    {
      printw("%10.6f MHz; %s: %s%s\n",
             (double)e->freq / 1000000.0, ch_lbl, ch_buf, role_tag);
    }

    attroff(A_DIM);
    attron(COLOR_PAIR(4));
  }
}
