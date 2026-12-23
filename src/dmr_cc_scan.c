/*-------------------------------------------------------------------------------
 * dmr_cc_scan.c
 * Passive Multi-Site DMR Tier III / Capacity Max Control Channel Survey
 *-----------------------------------------------------------------------------*/

#include "dsd.h"

#define CS_MAX_FREQS             64
#define CS_MAX_LPCNS             64
#define CS_MAX_TGS               256
#define CS_UI_MAX_SITE_LINES     2
#define CS_MAX_NBRS              16
#define CS_MAX_PENDING           16

#define CS_SETTLE_RTL_MS         200
#define CS_SETTLE_RIGCTL_MS      450
#define CS_DISC_DEAD_RTL_MS      1100
#define CS_DISC_DEAD_RIGCTL_MS   1600
#define CS_DISC_DMR_MS           2200
#define CS_DISC_CC_MS            2800
#define CS_DISC_CC_RAS_MS        3800
#define CS_DISC_CONFIRM_MS       150
#define CS_DISC_CM_NO_NBR_MS     1200
#define CS_MON_DWELL_MS          2900
#define CS_MON_SILENT_RTL_MS     1500
#define CS_MON_SILENT_RIGCTL_MS  1800
#define CS_MON_CM_FAST_RTL_MS     900
#define CS_MON_CM_FAST_RIGCTL_MS  1100
#define CS_MON_CM_FAST_CONFIRM_MS 650
#define CS_MON_CM_FULL_CONFIRM_MS 1000
#define CS_MON_CM_STATUS_HITS     2
#define CS_MON_CM_FULL_HITS       4
#define CS_MON_CM_ALOHA_HITS      6
#define CS_CM_NBR_BURST_GAP_MS   500
#define CS_MAX_REGS              256
#define CS_MAX_NET_BOUNDS        8
#define CS_REG_ROAM_WINDOW_MS    300000
#define CS_REG_BOUND_MIN_HITS    2

typedef enum {
  CS_STATE_IDLE = 0,
  CS_STATE_DISCOVER,
  CS_STATE_MONITOR
} cs_state_t;

typedef struct {
  uint32_t  radio_id;
  uint16_t  syscode;
  uint16_t  voted_mask;
  long long last_ms;
} cs_reg_t;

typedef struct {
  uint16_t net_key;
  uint8_t  hits[11];
  uint8_t  max_n;
} cs_net_bound_t;

typedef struct {
  uint16_t  syscode;
  uint16_t  lpcn;
  uint8_t   online;
  uint8_t   dwell_hits;
  long long last_hit_ms;
} cs_nbr_t;

typedef struct {
  long int  freq;
  int       csv_ch;
  int       csv_ch2;
  uint8_t   is_cap_plus_pair;
  uint8_t   has_col3;
  char      col3[64];
  uint8_t   is_cc;
  uint8_t   checked;
  uint8_t   is_capmax;
  uint8_t   nbr_survey_done;
  uint16_t  syscode;
  int       color_code;
  int       mfid;
  uint16_t  cc_lpcn;
  uint8_t   cc_lpcn_confirmed;
  uint16_t  seen_lpcns[CS_MAX_LPCNS];
  int       lpcn_count;
  uint32_t  seen_tgs[CS_MAX_TGS];
  int       tg_count;
  uint16_t  pend_lpcns[CS_MAX_PENDING];
  uint32_t  pend_lpcn_seq[CS_MAX_PENDING];
  int       pend_lpcn_count;
  uint32_t  pend_tgs[CS_MAX_PENDING];
  uint32_t  pend_tg_seq[CS_MAX_PENDING];
  int       pend_tg_count;
  uint32_t  grant_count;
  cs_nbr_t  nbrs[CS_MAX_NBRS];
  int       nbr_count;
  uint16_t  pend_nbr_sys[CS_MAX_PENDING];
  uint16_t  pend_nbr_lpcn[CS_MAX_PENDING];
  uint8_t   pend_nbr_online[CS_MAX_PENDING];
  uint32_t  pend_nbr_seq[CS_MAX_PENDING];
  int       pend_nbr_count;
  long long last_seen_ms;
  int       snr_db;
} cs_site_t;

typedef struct {
  cs_site_t  sites[CS_MAX_FREQS];
  int        site_count;
  cs_state_t state;
  int        cur_idx;
  int        mon_cc_total;
  long int   cur_tuned_freq;
  long long  tune_time_ms;
  long long  dwell_start_ms;
  long long  confirm_time_ms;
  long long  last_dmr_sync_ms;
  uint8_t    dmr_seen_on_freq;
  uint8_t    cc_seen_on_freq;
  uint8_t    tuned_since_tick;
  uint16_t   prev_hop_sys;
  uint16_t   pending_sys;
  uint16_t   first_nbr_sys;
  uint16_t   last_nbr_sys;
  int        pending_sys_hits;
  uint8_t    pending_sys_capmax;
  uint8_t    cur_sys_confirmed;
  uint8_t    dwell_cm_full_seen;
  uint8_t    dwell_cm_status_hits;
  uint8_t    dwell_aloha_hits;
  uint32_t   burst_seq;
  cs_reg_t   reg_seen[CS_MAX_REGS];
  int        reg_count;
  int        reg_next;
  cs_net_bound_t net_bounds[CS_MAX_NET_BOUNDS];
  int        net_bound_count;
  char       status_text[96];
  char       pending_log[160];
  char       csv_header[256];
  uint8_t    has_csv_header;
  uint8_t    dirty_csv;
  uint8_t    csv_truncated;
} dmr_cc_scan_ctx_t;

static dmr_cc_scan_ctx_t g_cs;

static long long cs_now_ms (void)
{
  struct timespec ts;
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
    return ((long long)ts.tv_sec * 1000LL) + ((long long)ts.tv_nsec / 1000000LL);
  return (long long)time(NULL) * 1000LL;
}

static int cs_can_tune (const dsd_opts * opts)
{
  if (opts == NULL)
    return 0;
  if (opts->use_rigctl == 1 && opts->rigctl_sockfd != 0)
    return 1;
  if (opts->audio_in_type == 3)
    return 1;
  return 0;
}

static int cs_freq_is_oor (const dsd_opts * opts, long int freq)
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

static long long cs_settle_ms (const dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return CS_SETTLE_RTL_MS;
  return CS_SETTLE_RIGCTL_MS;
}

static long long cs_disc_dead_ms (const dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return CS_DISC_DEAD_RTL_MS;
  return CS_DISC_DEAD_RIGCTL_MS;
}

static long long cs_mon_silent_ms (const dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return CS_MON_SILENT_RTL_MS;
  return CS_MON_SILENT_RIGCTL_MS;
}

static long long cs_mon_cm_fast_ms (const dsd_opts * opts)
{
  if (opts != NULL && opts->audio_in_type == 3)
    return CS_MON_CM_FAST_RTL_MS;
  return CS_MON_CM_FAST_RIGCTL_MS;
}

static int cs_is_settled (const dsd_opts * opts, long long now_ms)
{
  if (g_cs.tune_time_ms == 0)
    return 1;
  return ((now_ms - g_cs.tune_time_ms) >= cs_settle_ms(opts));
}

static int cs_freq_match (long int a, long int b)
{
  if (a <= 0 || b <= 0)
    return 0;
  return (labs(a - b) <= 500L);
}

static int cs_find_by_freq (long int freq)
{
  if (freq <= 0)
    return -1;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (cs_freq_match(g_cs.sites[i].freq, freq))
      return i;
  }
  return -1;
}

static int cs_count_ccs (void)
{
  int cnt = 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (g_cs.sites[i].is_cc)
      cnt++;
  }
  return cnt;
}

static int cs_collect_sorted_ccs (int order[CS_MAX_FREQS])
{
  int cnt = 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (g_cs.sites[i].is_cc)
      order[cnt++] = i;
  }
  for (int i = 1; i < cnt; i++)
  {
    int key = order[i];
    int j = i - 1;
    while (j >= 0)
    {
      const cs_site_t * a = &g_cs.sites[order[j]];
      const cs_site_t * b = &g_cs.sites[key];
      if (a->syscode < b->syscode || (a->syscode == b->syscode && a->freq <= b->freq))
        break;
      order[j + 1] = order[j];
      j--;
    }
    order[j + 1] = key;
  }
  return cnt;
}

static int cs_count_checked (void)
{
  int cnt = 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (g_cs.sites[i].checked)
      cnt++;
  }
  return cnt;
}

static int cs_syscode_owned_by_other (int self_idx, uint16_t syscode)
{
  if (syscode == 0)
    return 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (i != self_idx && g_cs.sites[i].is_cc && g_cs.sites[i].syscode == syscode)
      return 1;
  }
  return 0;
}

static void cs_add_lpcn (cs_site_t * s, uint16_t lpcn)
{
  if (s == NULL || lpcn == 0 || lpcn >= 0xFFF)
    return;
  for (int i = 0; i < s->lpcn_count; i++)
  {
    if (s->seen_lpcns[i] == lpcn)
      return;
  }
  if (s->lpcn_count >= CS_MAX_LPCNS)
    return;

  int pos = s->lpcn_count;
  while (pos > 0 && s->seen_lpcns[pos - 1] > lpcn)
  {
    s->seen_lpcns[pos] = s->seen_lpcns[pos - 1];
    pos--;
  }
  s->seen_lpcns[pos] = lpcn;
  s->lpcn_count++;
}

static void cs_add_tg (cs_site_t * s, uint32_t tg)
{
  if (s == NULL || tg == 0 || tg >= 0xFFFEC0)
    return;
  for (int i = 0; i < s->tg_count; i++)
  {
    if (s->seen_tgs[i] == tg)
      return;
  }
  if (s->tg_count >= CS_MAX_TGS)
    return;

  int pos = s->tg_count;
  while (pos > 0 && s->seen_tgs[pos - 1] > tg)
  {
    s->seen_tgs[pos] = s->seen_tgs[pos - 1];
    pos--;
  }
  s->seen_tgs[pos] = tg;
  s->tg_count++;
}

static int cs_has_lpcn (const cs_site_t * s, uint16_t lpcn)
{
  if (s == NULL || lpcn == 0 || lpcn >= 0xFFF)
    return 0;
  for (int i = 0; i < s->lpcn_count; i++)
  {
    if (s->seen_lpcns[i] == lpcn)
      return 1;
  }
  return 0;
}

static int cs_confirm_pending_lpcn (cs_site_t * s, uint16_t lpcn, uint32_t burst_seq)
{
  if (s == NULL || lpcn == 0 || lpcn >= 0xFFF)
    return 0;
  if (cs_has_lpcn(s, lpcn))
    return 1;

  for (int i = 0; i < s->pend_lpcn_count; i++)
  {
    if (s->pend_lpcns[i] == lpcn)
    {
      if (s->pend_lpcn_seq[i] == burst_seq)
        return 0;
      for (int j = i + 1; j < s->pend_lpcn_count; j++)
      {
        s->pend_lpcns[j - 1] = s->pend_lpcns[j];
        s->pend_lpcn_seq[j - 1] = s->pend_lpcn_seq[j];
      }
      s->pend_lpcn_count--;
      return 1;
    }
  }

  if (s->pend_lpcn_count >= CS_MAX_PENDING)
  {
    for (int j = 1; j < s->pend_lpcn_count; j++)
    {
      s->pend_lpcns[j - 1] = s->pend_lpcns[j];
      s->pend_lpcn_seq[j - 1] = s->pend_lpcn_seq[j];
    }
    s->pend_lpcn_count = CS_MAX_PENDING - 1;
  }
  s->pend_lpcns[s->pend_lpcn_count] = lpcn;
  s->pend_lpcn_seq[s->pend_lpcn_count] = burst_seq;
  s->pend_lpcn_count++;
  return 0;
}

static int cs_has_tg (const cs_site_t * s, uint32_t tg)
{
  if (s == NULL || tg == 0 || tg >= 0xFFFEC0)
    return 0;
  for (int i = 0; i < s->tg_count; i++)
  {
    if (s->seen_tgs[i] == tg)
      return 1;
  }
  return 0;
}

static int cs_confirm_pending_tg (cs_site_t * s, uint32_t tg, uint32_t burst_seq)
{
  if (s == NULL || tg == 0 || tg >= 0xFFFEC0)
    return 0;
  if (cs_has_tg(s, tg))
    return 1;

  for (int i = 0; i < s->pend_tg_count; i++)
  {
    if (s->pend_tgs[i] == tg)
    {
      if (s->pend_tg_seq[i] == burst_seq)
        return 0;
      for (int j = i + 1; j < s->pend_tg_count; j++)
      {
        s->pend_tgs[j - 1] = s->pend_tgs[j];
        s->pend_tg_seq[j - 1] = s->pend_tg_seq[j];
      }
      s->pend_tg_count--;
      return 1;
    }
  }

  if (s->pend_tg_count >= CS_MAX_PENDING)
  {
    for (int j = 1; j < s->pend_tg_count; j++)
    {
      s->pend_tgs[j - 1] = s->pend_tgs[j];
      s->pend_tg_seq[j - 1] = s->pend_tg_seq[j];
    }
    s->pend_tg_count = CS_MAX_PENDING - 1;
  }
  s->pend_tgs[s->pend_tg_count] = tg;
  s->pend_tg_seq[s->pend_tg_count] = burst_seq;
  s->pend_tg_count++;
  return 0;
}

static int cs_confirm_pending_nbr (cs_site_t * s, uint16_t nbr_sys, uint16_t nbr_lpcn,
                                   uint8_t online, uint32_t burst_seq)
{
  if (s == NULL || nbr_sys == 0)
    return 0;
  uint16_t norm_lpcn = (nbr_lpcn < 0xFFF) ? nbr_lpcn : 0;
  for (int i = 0; i < s->nbr_count; i++)
  {
    if (s->nbrs[i].syscode == nbr_sys &&
        (norm_lpcn == 0 || s->nbrs[i].lpcn == norm_lpcn) &&
        s->nbrs[i].online == online)
      return 1;
  }

  for (int i = 0; i < s->pend_nbr_count; i++)
  {
    if (s->pend_nbr_sys[i] == nbr_sys &&
        s->pend_nbr_lpcn[i] == norm_lpcn &&
        s->pend_nbr_online[i] == online)
    {
      if (s->pend_nbr_seq[i] == burst_seq)
        return 0;
      for (int j = i + 1; j < s->pend_nbr_count; j++)
      {
        s->pend_nbr_sys[j - 1] = s->pend_nbr_sys[j];
        s->pend_nbr_lpcn[j - 1] = s->pend_nbr_lpcn[j];
        s->pend_nbr_online[j - 1] = s->pend_nbr_online[j];
        s->pend_nbr_seq[j - 1] = s->pend_nbr_seq[j];
      }
      s->pend_nbr_count--;
      return 1;
    }
  }

  if (s->pend_nbr_count >= CS_MAX_PENDING)
  {
    for (int j = 1; j < s->pend_nbr_count; j++)
    {
      s->pend_nbr_sys[j - 1] = s->pend_nbr_sys[j];
      s->pend_nbr_lpcn[j - 1] = s->pend_nbr_lpcn[j];
      s->pend_nbr_online[j - 1] = s->pend_nbr_online[j];
      s->pend_nbr_seq[j - 1] = s->pend_nbr_seq[j];
    }
    s->pend_nbr_count = CS_MAX_PENDING - 1;
  }
  s->pend_nbr_sys[s->pend_nbr_count] = nbr_sys;
  s->pend_nbr_lpcn[s->pend_nbr_count] = norm_lpcn;
  s->pend_nbr_online[s->pend_nbr_count] = online;
  s->pend_nbr_seq[s->pend_nbr_count] = burst_seq;
  s->pend_nbr_count++;
  return 0;
}

static int cs_add_nbr (cs_site_t * s, uint16_t nbr_sys, uint16_t nbr_lpcn, uint8_t online)
{
  if (s == NULL || nbr_sys == 0)
    return 0;
  for (int i = 0; i < s->nbr_count; i++)
  {
    if (s->nbrs[i].syscode == nbr_sys)
    {
      if (nbr_lpcn != 0 && nbr_lpcn < 0xFFF)
        s->nbrs[i].lpcn = nbr_lpcn;
      s->nbrs[i].online = online;
      return 0;
    }
  }
  if (s->nbr_count >= CS_MAX_NBRS)
    return 0;

  int pos = s->nbr_count;
  while (pos > 0 && s->nbrs[pos - 1].syscode > nbr_sys)
  {
    s->nbrs[pos] = s->nbrs[pos - 1];
    pos--;
  }
  s->nbrs[pos].syscode = nbr_sys;
  s->nbrs[pos].lpcn = (nbr_lpcn < 0xFFF) ? nbr_lpcn : 0;
  s->nbrs[pos].online = online;
  s->nbr_count++;
  return 1;
}

static int cs_csv_entry_before (const cs_site_t * a, const cs_site_t * b)
{
  int a_mapped = (a->csv_ch > 0);
  int b_mapped = (b->csv_ch > 0);
  if (a_mapped != b_mapped)
    return a_mapped;
  if (a_mapped && a->csv_ch != b->csv_ch)
    return a->csv_ch < b->csv_ch;
  return a->freq < b->freq;
}

static int cs_save_csv (dsd_opts * opts)
{
  if (opts == NULL || opts->chan_in_file[0] == '\0' || g_cs.site_count <= 0 || g_cs.csv_truncated)
    return 0;

  char tmp_path[1040];
  snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", opts->chan_in_file);

  FILE * fp = fopen(tmp_path, "w");
  int used_tmp = (fp != NULL);
  if (fp == NULL)
    fp = fopen(opts->chan_in_file, "w");
  if (fp == NULL)
  {
    fprintf(stderr, "\n [CC SCAN] Failed to open '%s' for saving.\n", opts->chan_in_file);
    return 0;
  }

  const char * hdr = (g_cs.has_csv_header && g_cs.csv_header[0] != '\0')
                       ? g_cs.csv_header
                       : "ChannelNumber(dec),frequency(Hz)";
  fprintf(fp, "%s\n", hdr);

  int order[CS_MAX_FREQS];
  int n = g_cs.site_count;
  if (n > CS_MAX_FREQS)
    n = CS_MAX_FREQS;
  for (int i = 0; i < n; i++)
    order[i] = i;
  for (int i = 1; i < n; i++)
  {
    int idx = order[i];
    int j = i - 1;
    while (j >= 0 && cs_csv_entry_before(&g_cs.sites[idx], &g_cs.sites[order[j]]))
    {
      order[j + 1] = order[j];
      j--;
    }
    order[j + 1] = idx;
  }

  for (int i = 0; i < n; i++)
  {
    const cs_site_t * s = &g_cs.sites[order[i]];
    int ch = (s->csv_ch > 0) ? s->csv_ch : 0;
    if (s->is_cap_plus_pair && s->csv_ch > 0 && s->csv_ch2 == s->csv_ch + 1)
    {
      if (s->has_col3 && s->col3[0] != '\0')
      {
        fprintf(fp, "%d,%ld,%s\n", s->csv_ch, s->freq, s->col3);
        fprintf(fp, "%d,%ld,%s\n", s->csv_ch2, s->freq, s->col3);
      }
      else
      {
        fprintf(fp, "%d,%ld\n", s->csv_ch, s->freq);
        fprintf(fp, "%d,%ld\n", s->csv_ch2, s->freq);
      }
    }
    else if (s->has_col3 && s->col3[0] != '\0')
    {
      fprintf(fp, "%d,%ld,%s\n", ch, s->freq, s->col3);
    }
    else
    {
      fprintf(fp, "%d,%ld\n", ch, s->freq);
    }
  }

  int write_err = ferror(fp);
  if (fclose(fp) != 0)
    write_err = 1;
  if (write_err)
    return 0;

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
          size_t rd;
          while ((rd = fread(buf, 1, sizeof(buf), src)) > 0)
            fwrite(buf, 1, rd, dst);
          int copy_err = (ferror(dst) || ferror(src));
          fclose(src);
          if (fclose(dst) != 0)
            copy_err = 1;
          if (!copy_err)
          {
            remove(tmp_path);
            return 1;
          }
          return 0;
        }
        if (src != NULL) fclose(src);
        if (dst != NULL) fclose(dst);
        return 0;
      }
    }
  }
  return 1;
}

static void cs_record_cc_lpcn (dsd_opts * opts, dsd_state * state, cs_site_t * s, uint16_t lpcn, int allow_overwrite, int write_csv)
{
  if (s == NULL || lpcn == 0 || lpcn >= 0xFFF)
    return;

  if (s->cc_lpcn == 0 || allow_overwrite || (write_csv && !s->cc_lpcn_confirmed))
  {
    s->cc_lpcn = lpcn;
    if (write_csv)
    {
      s->cc_lpcn_confirmed = 1;
      int old_ch = s->csv_ch;
      int old_ch2 = s->csv_ch2;
      uint8_t old_pair = s->is_cap_plus_pair;
      if (state != NULL && s->freq > 0)
      {
        if (old_ch > 0 && old_ch < 0xFFFF && old_ch != (int)lpcn &&
            cs_freq_match(state->trunk_chan_map[old_ch], s->freq))
          state->trunk_chan_map[old_ch] = 0;
        if (old_pair && old_ch2 > 0 && old_ch2 < 0xFFFF && old_ch2 != (int)lpcn &&
            cs_freq_match(state->trunk_chan_map[old_ch2], s->freq))
          state->trunk_chan_map[old_ch2] = 0;
        state->trunk_chan_map[lpcn] = s->freq;
      }
      if (s->csv_ch != (int)lpcn || s->is_cap_plus_pair)
      {
        s->csv_ch = (int)lpcn;
        s->csv_ch2 = 0;
        s->is_cap_plus_pair = 0;
        dmr_lcn_finder_sync_csv_chan(s->freq, (int)lpcn);
        g_cs.dirty_csv = 1;
        if (opts != NULL && cs_save_csv(opts))
          g_cs.dirty_csv = 0;
      }
    }
  }
  cs_add_lpcn(s, lpcn);
}

static void cs_cross_link_site (dsd_opts * opts, dsd_state * state, int idx)
{
  if (idx < 0 || idx >= g_cs.site_count)
    return;
  cs_site_t * target = &g_cs.sites[idx];
  if (target->syscode == 0)
    return;

  for (int i = 0; i < g_cs.site_count; i++)
  {
    cs_site_t * src = &g_cs.sites[i];
    for (int n = 0; n < src->nbr_count; n++)
    {
      if (src->nbrs[n].syscode == target->syscode && src->nbrs[n].lpcn != 0)
        cs_record_cc_lpcn(opts, state, target, src->nbrs[n].lpcn, 0, 1);
    }
  }
}

static void cs_sync_entries_from_state (dsd_state * state)
{
  if (state == NULL)
    return;
  if (g_cs.site_count == 0 && state->lcn_freq_count > 0)
  {
    for (int i = 0; i < state->lcn_freq_count && i < LCN_MAX; i++)
    {
      long int f = state->trunk_lcn_freq[i];
      if (f > 0 && cs_find_by_freq(f) < 0)
        dmr_cc_scan_register_csv_row(0, f, NULL);
    }
  }
  for (int i = 0; i < g_cs.site_count; i++)
  {
    cs_site_t * s = &g_cs.sites[i];
    if (s->csv_ch == 0)
    {
      for (int ch = 1; ch < 0xFFFF; ch++)
      {
        if (cs_freq_match(state->trunk_chan_map[ch], s->freq))
        {
          s->csv_ch = ch;
          if (ch <= 31 && (ch & 1) == 1 && cs_freq_match(state->trunk_chan_map[ch + 1], s->freq))
          {
            s->csv_ch2 = ch + 1;
            s->is_cap_plus_pair = 1;
          }
          break;
        }
      }
    }
  }
}

static void cs_update_status_text (void)
{
  int cc_cnt = cs_count_ccs();
  const char * cc_lbl = (cc_cnt == 1) ? "CC" : "CCs";
  if (g_cs.site_count == 0)
  {
    snprintf(g_cs.status_text, sizeof(g_cs.status_text), "No frequencies loaded (-C)");
    return;
  }

  double mhz = (g_cs.cur_tuned_freq > 0) ? ((double)g_cs.cur_tuned_freq / 1000000.0) : 0.0;
  switch (g_cs.state)
  {
    case CS_STATE_IDLE:
      snprintf(g_cs.status_text, sizeof(g_cs.status_text), "Idle (%d %s)", cc_cnt, cc_lbl);
      break;
    case CS_STATE_DISCOVER:
      snprintf(g_cs.status_text, sizeof(g_cs.status_text),
               "Discovering %d/%d (%.6f MHz, %d %s)",
               cs_count_checked(), g_cs.site_count,
               mhz, cc_cnt, cc_lbl);
      break;
    case CS_STATE_MONITOR:
      snprintf(g_cs.status_text, sizeof(g_cs.status_text), "Monitoring %d %s", cc_cnt, cc_lbl);
      break;
  }
}

static uint16_t cs_t3_net_key (uint16_t syscode)
{
  if (syscode == 0)
    return 0;
  uint16_t net = 0, site = 0, def_n = 1;
  uint8_t model = (uint8_t)((syscode >> 12) & 0x3);
  dmr_parse_t3_syscode(syscode, &net, &site, &def_n, NULL, 0);
  return (uint16_t)(0x8000U | ((uint16_t)model << 10) | (net & 0x03FFU));
}

static int cs_same_t3_net (uint16_t a, uint16_t b)
{
  if (a == 0 || b == 0)
    return 0;
  if (((a >> 12) & 0x3) != ((b >> 12) & 0x3))
    return 0;
  uint16_t net_a = 0, site_a = 0, n_a = 1;
  uint16_t net_b = 0, site_b = 0, n_b = 1;
  dmr_parse_t3_syscode(a, &net_a, &site_a, &n_a, NULL, 0);
  dmr_parse_t3_syscode(b, &net_b, &site_b, &n_b, NULL, 0);
  return (net_a == net_b);
}

static void cs_sync_net_syscodes_to_state (dsd_opts * opts, dsd_state * state, uint16_t active_sys)
{
  if (state == NULL || active_sys == 0)
    return;

  dmr_record_t3_syscode(state, active_sys, 0);
  for (int i = 0; i < g_cs.site_count; i++)
  {
    const cs_site_t * s = &g_cs.sites[i];
    if (!s->is_cc)
      continue;
    if (cs_same_t3_net(active_sys, s->syscode))
      dmr_record_t3_syscode(state, s->syscode, 1);
    for (int n = 0; n < s->nbr_count; n++)
    {
      uint16_t nbr_sys = s->nbrs[n].syscode;
      if (cs_same_t3_net(active_sys, nbr_sys))
        dmr_record_t3_syscode(state, nbr_sys, 1);
    }
  }
  if (opts != NULL)
    dmr_refresh_t3_site_parms(opts, state);
}

static void cs_reset_dwell_nbr_hits (int idx)
{
  if (idx < 0 || idx >= g_cs.site_count)
    return;
  cs_site_t * s = &g_cs.sites[idx];
  for (int i = 0; i < s->nbr_count; i++)
  {
    s->nbrs[i].dwell_hits = 0;
    s->nbrs[i].last_hit_ms = 0;
  }
}

static int cs_tune (dsd_opts * opts, dsd_state * state, int idx)
{
  if (opts == NULL || state == NULL || idx < 0 || idx >= g_cs.site_count)
    return 0;

  long int target_freq = g_cs.sites[idx].freq;
  if (target_freq <= 0)
    return 0;

  int prev_idx = g_cs.cur_idx;
  long int cur_f = trunk_get_current_freq(opts, state);
  if (cs_freq_match(cur_f, target_freq) && cs_freq_match(g_cs.cur_tuned_freq, target_freq))
  {
    g_cs.cur_idx = idx;
    g_cs.dwell_start_ms = cs_now_ms();
    g_cs.confirm_time_ms = g_cs.cur_sys_confirmed ? g_cs.dwell_start_ms : 0;
    g_cs.dwell_cm_full_seen = 0;
    g_cs.dwell_cm_status_hits = 0;
    g_cs.dwell_aloha_hits = 0;
    g_cs.first_nbr_sys = 0;
    g_cs.last_nbr_sys = 0;
    cs_reset_dwell_nbr_hits(idx);
    if (!g_cs.cur_sys_confirmed)
    {
      g_cs.pending_sys = 0;
      g_cs.pending_sys_hits = 0;
      g_cs.pending_sys_capmax = 0;
      g_cs.dmr_seen_on_freq = 0;
      g_cs.cc_seen_on_freq = 0;
    }
    return 0;
  }

  g_cs.prev_hop_sys = (prev_idx >= 0 && prev_idx < g_cs.site_count) ? g_cs.sites[prev_idx].syscode : 0;
  if (g_cs.prev_hop_sys == 0 && state->dmr_t3_syscode != 0)
    g_cs.prev_hop_sys = (uint16_t)state->dmr_t3_syscode;
  g_cs.cur_idx = idx;
  g_cs.pending_sys = 0;
  g_cs.pending_sys_hits = 0;
  g_cs.pending_sys_capmax = 0;
  g_cs.cur_sys_confirmed = 0;
  g_cs.confirm_time_ms = 0;
  g_cs.dwell_cm_full_seen = 0;
  g_cs.dwell_cm_status_hits = 0;
  g_cs.dwell_aloha_hits = 0;
  g_cs.first_nbr_sys = 0;
  g_cs.last_nbr_sys = 0;
  cs_reset_dwell_nbr_hits(idx);

  int same_net = cs_same_t3_net(g_cs.prev_hop_sys, g_cs.sites[idx].syscode);

  dmr_reset_blocks(opts, state);
  trunk_set_t3_cc_lpcn(0);
  if (!same_net)
  {
    state->dmr_t3_syscode = 0;
    state->dmr_is_ras = 0;
    state->dmr_ras_status = 0;
    if (g_cs.prev_hop_sys != 0 && g_cs.sites[idx].syscode != 0)
      ras_clear_auto_key(state);
    state->dmr_mfid = -1;
    state->dmr_branding[0] = '\0';
    state->dmr_branding_sub[0] = '\0';
    state->dmr_site_parms[0] = '\0';
  }
  if (g_cs.sites[idx].syscode != 0 && state->dmr_branding[0] == '\0')
  {
    if (g_cs.sites[idx].is_capmax || dmr_cc_scan_net_is_capmax(g_cs.sites[idx].syscode))
    {
      snprintf(state->dmr_branding, sizeof(state->dmr_branding), "Motorola");
    }
    else
    {
      int net_mfid = dmr_cc_scan_net_mfid(g_cs.sites[idx].syscode);
      const char * brand = dmr_mfid_name(net_mfid);
      if (brand != NULL)
      {
        state->dmr_mfid = net_mfid;
        snprintf(state->dmr_branding, sizeof(state->dmr_branding), "%s", brand);
      }
    }
  }
  dmr_active_channel_clear(state);
  dmr_known_channels_clear(state);
  state->dmr_neighbor_count = 0;
  state->p25_cc_freq = 0;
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

  g_cs.cur_tuned_freq = target_freq;
  g_cs.tune_time_ms = cs_now_ms();
  g_cs.dwell_start_ms = g_cs.tune_time_ms;
  g_cs.last_dmr_sync_ms = g_cs.tune_time_ms;
  g_cs.tuned_since_tick = 1;
  g_cs.dmr_seen_on_freq = 0;
  g_cs.cc_seen_on_freq = 0;
  state->last_cc_sync_time = time(NULL);
  return 1;
}

static int cs_current_site_idx (const dsd_opts * opts, const dsd_state * state)
{
  if (cs_can_tune(opts) && g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count)
    return g_cs.cur_idx;
  long int cur_f = trunk_get_current_freq((dsd_opts *)opts, (dsd_state *)state);
  if (cur_f <= 0)
    cur_f = g_cs.cur_tuned_freq;
  int idx = cs_find_by_freq(cur_f);
  if (idx < 0 && g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count)
    idx = g_cs.cur_idx;
  return idx;
}

void dmr_cc_scan_reset (void)
{
  memset(&g_cs, 0, sizeof(g_cs));
  g_cs.cur_idx = -1;
  for (int i = 0; i < CS_MAX_FREQS; i++)
  {
    g_cs.sites[i].color_code = -1;
    g_cs.sites[i].mfid = -1;
    g_cs.sites[i].snr_db = -1;
  }
}

void dmr_cc_scan_set_header (const char * header_line)
{
  if (header_line == NULL || header_line[0] == '\0')
    return;
  snprintf(g_cs.csv_header, sizeof(g_cs.csv_header), "%s", header_line);
  g_cs.has_csv_header = 1;
}

void dmr_cc_scan_register_csv_row (long int chan_num, long int freq, const char * col3_raw)
{
  if (freq <= 0)
    return;

  int idx = cs_find_by_freq(freq);
  if (idx >= 0)
  {
    cs_site_t * s = &g_cs.sites[idx];
    if (chan_num > 0)
    {
      if (s->csv_ch == 0)
      {
        s->csv_ch = (int)chan_num;
      }
      else if (chan_num == s->csv_ch || (s->is_cap_plus_pair && chan_num == s->csv_ch2))
      {
        /* Already represented */
      }
      else if (!s->is_cap_plus_pair && chan_num == s->csv_ch + 1 && (s->csv_ch & 1) == 1 && s->csv_ch <= 31)
      {
        s->csv_ch2 = (int)chan_num;
        s->is_cap_plus_pair = 1;
      }
      else if (!s->is_cap_plus_pair && s->csv_ch == chan_num + 1 && (chan_num & 1) == 1 && chan_num <= 31)
      {
        s->csv_ch2 = s->csv_ch;
        s->csv_ch = (int)chan_num;
        s->is_cap_plus_pair = 1;
      }
      else
      {
        g_cs.csv_truncated = 1;
      }
    }
    if (col3_raw != NULL && col3_raw[0] != '\0' && !s->has_col3)
    {
      snprintf(s->col3, sizeof(s->col3), "%s", col3_raw);
      s->has_col3 = 1;
    }
    return;
  }

  if (g_cs.site_count >= CS_MAX_FREQS)
  {
    g_cs.csv_truncated = 1;
    return;
  }

  cs_site_t * s = &g_cs.sites[g_cs.site_count++];
  memset(s, 0, sizeof(*s));
  s->freq = freq;
  s->csv_ch = (chan_num > 0) ? (int)chan_num : 0;
  if (col3_raw != NULL && col3_raw[0] != '\0')
  {
    snprintf(s->col3, sizeof(s->col3), "%s", col3_raw);
    s->has_col3 = 1;
  }
  s->color_code = -1;
  s->mfid = -1;
  s->snr_db = -1;
}

void dmr_cc_scan_sync_csv_chan (long int freq, int ch1, int ch2, uint8_t is_cap_plus_pair)
{
  int idx = cs_find_by_freq(freq);
  if (idx < 0)
    return;
  cs_site_t * s = &g_cs.sites[idx];
  s->csv_ch = (ch1 > 0) ? ch1 : 0;
  s->csv_ch2 = (is_cap_plus_pair && ch2 > 0) ? ch2 : 0;
  s->is_cap_plus_pair = (is_cap_plus_pair && s->csv_ch > 0 && s->csv_ch2 == s->csv_ch + 1) ? 1 : 0;
}

static void cs_flush_pending_log (void)
{
  if (g_cs.pending_log[0] != '\0')
  {
    fprintf(stderr, "%s", g_cs.pending_log);
    g_cs.pending_log[0] = '\0';
  }
}

void dmr_cc_scan_start (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL)
    return;

  cs_sync_entries_from_state(state);

  if (g_cs.site_count == 0)
  {
    opts->dmr_cc_scan = 0;
    g_cs.state = CS_STATE_IDLE;
    cs_update_status_text();
    fprintf(stderr, "%s[CC SCAN] No frequencies loaded. Pass -C <file.csv>.%s\n", KYEL, KNRM);
    return;
  }

  if (opts->dmr_lcn_finder == 1)
    dmr_lcn_finder_stop(opts, state);

  opts->dmr_cc_scan = 1;
  opts->scanner_mode = 0;
  if (state->event_history_s != NULL)
  {
    init_event_history(&state->event_history_s[0], 0, 1);
    init_event_history(&state->event_history_s[1], 0, 1);
  }

  g_cs.pending_log[0] = '\0';
  g_cs.mon_cc_total = cs_count_ccs();
  g_cs.tuned_since_tick = 0;
  g_cs.dmr_seen_on_freq = 0;
  g_cs.cc_seen_on_freq = 0;
  g_cs.prev_hop_sys = 0;
  g_cs.pending_sys = 0;
  g_cs.pending_sys_hits = 0;
  g_cs.pending_sys_capmax = 0;
  g_cs.cur_sys_confirmed = 0;
  g_cs.confirm_time_ms = 0;
  g_cs.dwell_cm_full_seen = 0;
  g_cs.dwell_cm_status_hits = 0;
  g_cs.dwell_aloha_hits = 0;
  g_cs.first_nbr_sys = 0;
  g_cs.last_nbr_sys = 0;

  g_cs.state = CS_STATE_DISCOVER;
  for (int i = 0; i < g_cs.site_count; i++)
    g_cs.sites[i].checked = 0;

  g_cs.cur_idx = 0;
  cs_reset_dwell_nbr_hits(0);
  g_cs.cur_tuned_freq = 0;
  g_cs.tune_time_ms = cs_now_ms();
  g_cs.dwell_start_ms = g_cs.tune_time_ms;
  g_cs.last_dmr_sync_ms = g_cs.tune_time_ms;
  if (cs_can_tune(opts))
  {
    long int cur_f = trunk_get_current_freq(opts, state);
    if (cs_freq_match(cur_f, g_cs.sites[0].freq))
    {
      g_cs.cur_tuned_freq = g_cs.sites[0].freq;
      opts->p25_is_tuned = 0;
      state->p25_vc_freq[0] = 0;
      state->p25_vc_freq[1] = 0;
      state->last_cc_sync_time = time(NULL);
      dmr_active_channel_clear(state);
      dmr_known_channels_clear(state);
    }
    else
    {
      cs_tune(opts, state, 0);
    }
  }

  cs_update_status_text();
  fprintf(stderr, "%s[CC SCAN] Started passive network CC survey (%d frequencies in list, starting at %.6f MHz).%s\n",
          KGRN, g_cs.site_count, (double)g_cs.sites[0].freq / 1000000.0, KNRM);
}

void dmr_cc_scan_stop (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL)
    return;

  opts->dmr_cc_scan = 0;
  g_cs.state = CS_STATE_IDLE;
  if (state != NULL && state->event_history_s != NULL)
  {
    init_event_history(&state->event_history_s[0], 0, 1);
    init_event_history(&state->event_history_s[1], 0, 1);
  }
  cs_update_status_text();
  if (g_cs.dirty_csv && cs_save_csv(opts))
    g_cs.dirty_csv = 0;
  cs_flush_pending_log();
  dmr_cc_scan_print_summary(opts);

  if (state != NULL && opts->p25_trunk == 1 && state->p25_cc_freq != 0 && cs_can_tune(opts))
  {
    long int saved_cc_freq = state->p25_cc_freq;
    int idx = cs_find_by_freq(saved_cc_freq);
    if (idx >= 0)
      cs_tune(opts, state, idx);
    state->p25_cc_freq = saved_cc_freq;
    state->last_cc_sync_time = time(NULL);
  }
}

void dmr_cc_scan_toggle (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL)
    return;
  if (opts->dmr_cc_scan == 1)
    dmr_cc_scan_stop(opts, state);
  else
    dmr_cc_scan_start(opts, state);
}

static void cs_clear_site_discovered_data (cs_site_t * s)
{
  if (s == NULL)
    return;
  s->is_cc = 0;
  s->checked = 0;
  s->is_capmax = 0;
  s->nbr_survey_done = 0;
  s->syscode = 0;
  s->color_code = -1;
  s->mfid = -1;
  s->cc_lpcn = 0;
  s->cc_lpcn_confirmed = 0;
  s->lpcn_count = 0;
  s->tg_count = 0;
  s->pend_lpcn_count = 0;
  s->pend_tg_count = 0;
  s->grant_count = 0;
  s->nbr_count = 0;
  s->pend_nbr_count = 0;
  s->last_seen_ms = 0;
  s->snr_db = -1;
}

void dmr_cc_scan_rediscover (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL)
    return;

  for (int i = 0; i < g_cs.site_count; i++)
    cs_clear_site_discovered_data(&g_cs.sites[i]);
  g_cs.reg_count = 0;
  g_cs.reg_next = 0;
  g_cs.net_bound_count = 0;
  g_cs.mon_cc_total = 0;
  dmr_cc_scan_start(opts, state);
  fprintf(stderr, "%s[CC SCAN] Rediscovering control channels across all %d frequencies.%s\n",
          KYEL, g_cs.site_count, KNRM);
}

static int cs_advance_discover (dsd_opts * opts, dsd_state * state)
{
  if (g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count)
    g_cs.sites[g_cs.cur_idx].checked = 1;

  for (int step = 1; step <= g_cs.site_count; step++)
  {
    int next = (g_cs.cur_idx + step) % g_cs.site_count;
    if (!g_cs.sites[next].checked)
    {
      int tuned = cs_tune(opts, state, next);
      cs_update_status_text();
      return tuned;
    }
  }

  g_cs.mon_cc_total = cs_count_ccs();
  if (g_cs.mon_cc_total > 0)
  {
    int order[CS_MAX_FREQS];
    int cnt = cs_collect_sorted_ccs(order);
    g_cs.state = CS_STATE_MONITOR;
    int first_cc = (cnt > 1 && order[0] == g_cs.cur_idx) ? order[1] : ((cnt > 0) ? order[0] : -1);
    fprintf(stderr, "%s[CC SCAN] Discovery complete: monitoring %d control channel(s).%s\n",
            KGRN, g_cs.mon_cc_total, KNRM);
    int tuned = (first_cc >= 0) ? cs_tune(opts, state, first_cc) : 0;
    cs_update_status_text();
    return tuned;
  }

  for (int i = 0; i < g_cs.site_count; i++)
    g_cs.sites[i].checked = 0;
  int next = (g_cs.cur_idx + 1) % g_cs.site_count;
  int tuned = cs_tune(opts, state, next);
  cs_update_status_text();
  return tuned;
}

static int cs_advance_monitor (dsd_opts * opts, dsd_state * state)
{
  g_cs.mon_cc_total = cs_count_ccs();
  if (g_cs.mon_cc_total <= 0)
  {
    g_cs.state = CS_STATE_DISCOVER;
    for (int i = 0; i < g_cs.site_count; i++)
      g_cs.sites[i].checked = 0;
    return cs_advance_discover(opts, state);
  }
  if (g_cs.mon_cc_total == 1 && g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count && g_cs.sites[g_cs.cur_idx].is_cc)
  {
    g_cs.dwell_start_ms = cs_now_ms();
    cs_update_status_text();
    return 0;
  }

  int order[CS_MAX_FREQS];
  int cnt = cs_collect_sorted_ccs(order);
  if (cnt <= 0)
    return 0;

  int next = order[0];
  for (int i = 0; i < cnt; i++)
  {
    if (order[i] == g_cs.cur_idx)
    {
      next = order[(i + 1) % cnt];
      break;
    }
  }
  int tuned = cs_tune(opts, state, next);
  cs_update_status_text();
  return tuned;
}

static void cs_update_snr_from_spyserver (const dsd_opts * opts)
{
#ifdef USE_RTLSDR
  if (opts != NULL && opts->audio_in_type == 3 && opts->spyserver_enabled == 1)
  {
    if (spyserver_get_error(NULL, 0, NULL, NULL) != 0)
    {
      for (int i = 0; i < g_cs.site_count; i++)
        g_cs.sites[i].snr_db = -1;
      return;
    }
    for (int i = 0; i < g_cs.site_count; i++)
    {
      if (cs_freq_is_oor(opts, g_cs.sites[i].freq))
      {
        g_cs.sites[i].snr_db = -1;
      }
      else
      {
        int snr = spyserver_get_freq_snr_db((uint32_t)g_cs.sites[i].freq);
        if (snr >= 0)
          g_cs.sites[i].snr_db = snr;
      }
    }
    if (g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count &&
        !cs_freq_is_oor(opts, g_cs.sites[g_cs.cur_idx].freq))
    {
      int cur_snr = spyserver_get_snr_db();
      if (cur_snr >= 0)
        g_cs.sites[g_cs.cur_idx].snr_db = cur_snr;
    }
  }
#else
  UNUSED(opts);
#endif
}

int dmr_cc_scan_tick (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0)
    return 0;

  cs_flush_pending_log();

  if (g_cs.site_count <= 0)
  {
    cs_update_status_text();
    return 0;
  }

  long long now_ms = cs_now_ms();
  cs_update_status_text();
  cs_update_snr_from_spyserver(opts);

  if (!cs_can_tune(opts))
    return 0;

#ifdef USE_RTLSDR
  if (opts->audio_in_type == 3 && opts->spyserver_enabled == 1 &&
      spyserver_get_error(NULL, 0, NULL, NULL) != 0)
  {
    g_cs.dwell_start_ms = now_ms;
    g_cs.tune_time_ms = now_ms;
    if (g_cs.confirm_time_ms > 0)
      g_cs.confirm_time_ms = now_ms;
    return 0;
  }
#endif

  if (g_cs.tuned_since_tick)
  {
    g_cs.tuned_since_tick = 0;
    return 1;
  }

  if (g_cs.state == CS_STATE_DISCOVER)
  {
    long long elapsed = now_ms - g_cs.dwell_start_ms;
    long long post_confirm = (g_cs.confirm_time_ms > 0) ? (now_ms - g_cs.confirm_time_ms) : 0;
    int disc_fast_ready = 0;
    if (g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count &&
        g_cs.cur_sys_confirmed &&
        g_cs.sites[g_cs.cur_idx].is_cc &&
        g_cs.confirm_time_ms > 0)
    {
      const cs_site_t * s = &g_cs.sites[g_cs.cur_idx];
      if (!s->is_capmax)
      {
        disc_fast_ready = (post_confirm >= CS_DISC_CONFIRM_MS);
      }
      else
      {
        long long need_confirm = g_cs.dwell_cm_full_seen ? CS_MON_CM_FULL_CONFIRM_MS : CS_MON_CM_FAST_CONFIRM_MS;
        int cm_hits_ok = g_cs.dwell_cm_full_seen
                           ? (g_cs.dwell_cm_status_hits >= CS_MON_CM_FULL_HITS)
                           : (g_cs.dwell_cm_status_hits >= CS_MON_CM_STATUS_HITS ||
                              g_cs.dwell_aloha_hits >= CS_MON_CM_ALOHA_HITS);
        int cm_nbrs_ok = s->nbr_survey_done ||
                         (s->nbr_count == 0 && s->pend_nbr_count == 0 && post_confirm >= CS_DISC_CM_NO_NBR_MS);
        disc_fast_ready = (post_confirm >= need_confirm && cm_hits_ok && cm_nbrs_ok);
      }
    }
    long long limit = cs_disc_dead_ms(opts);
    if (g_cs.cc_seen_on_freq)
    {
      if (g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count &&
          g_cs.sites[g_cs.cur_idx].is_capmax &&
          g_cs.sites[g_cs.cur_idx].pend_nbr_count > 0)
        limit = CS_DISC_CC_RAS_MS;
      else
        limit = CS_DISC_CC_MS;
    }
    else if (g_cs.dmr_seen_on_freq)
      limit = CS_DISC_DMR_MS;
#ifdef USE_RTLSDR
    else if (opts->audio_in_type == 3 && opts->spyserver_enabled == 1 && elapsed >= 350)
    {
      if (cs_freq_is_oor(opts, g_cs.cur_tuned_freq))
      {
        limit = 350;
      }
      else
      {
        int cur_snr = spyserver_get_fast_freq_snr_db((uint32_t)g_cs.cur_tuned_freq);
        if (cur_snr >= 0 && cur_snr < 4)
          limit = 350;
      }
    }
#endif

    if (disc_fast_ready || elapsed >= limit)
    {
      if (g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count &&
          g_cs.cur_sys_confirmed && g_cs.sites[g_cs.cur_idx].is_cc && g_cs.sites[g_cs.cur_idx].is_capmax)
        g_cs.sites[g_cs.cur_idx].nbr_survey_done = 1;
      return cs_advance_discover(opts, state);
    }
    return 0;
  }

  if (g_cs.state == CS_STATE_MONITOR)
  {
    long long elapsed = now_ms - g_cs.dwell_start_ms;
    long long post_confirm = (g_cs.confirm_time_ms > 0) ? (now_ms - g_cs.confirm_time_ms) : 0;
    long long need_confirm = g_cs.dwell_cm_full_seen ? CS_MON_CM_FULL_CONFIRM_MS : CS_MON_CM_FAST_CONFIRM_MS;
    int cm_hits_ok = g_cs.dwell_cm_full_seen
                       ? (g_cs.dwell_cm_status_hits >= CS_MON_CM_FULL_HITS)
                       : (g_cs.dwell_cm_status_hits >= CS_MON_CM_STATUS_HITS || g_cs.dwell_aloha_hits >= CS_MON_CM_ALOHA_HITS);
    int cm_fast_ready = (g_cs.mon_cc_total > 1 &&
                         g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count &&
                         g_cs.cur_sys_confirmed &&
                         g_cs.sites[g_cs.cur_idx].is_cc &&
                         g_cs.sites[g_cs.cur_idx].is_capmax &&
                         g_cs.sites[g_cs.cur_idx].nbr_survey_done &&
                         g_cs.confirm_time_ms > 0 &&
                         post_confirm >= need_confirm &&
                         cm_hits_ok &&
                         elapsed >= cs_mon_cm_fast_ms(opts));
    long long limit = g_cs.dmr_seen_on_freq ? CS_MON_DWELL_MS : cs_mon_silent_ms(opts);
    if (cm_fast_ready || elapsed >= limit)
    {
      if (g_cs.cur_idx >= 0 && g_cs.cur_idx < g_cs.site_count)
      {
        cs_site_t * s = &g_cs.sites[g_cs.cur_idx];
        if (g_cs.cur_sys_confirmed && s->is_cc && s->is_capmax)
          s->nbr_survey_done = 1;
      }
      return cs_advance_monitor(opts, state);
    }
    return 0;
  }

  return 0;
}

void dmr_cc_scan_on_burst (dsd_opts * opts, dsd_state * state)
{
  UNUSED(state);
  if (opts == NULL || opts->dmr_cc_scan == 0)
    return;

  g_cs.burst_seq++;
  if (g_cs.burst_seq == 0)
    g_cs.burst_seq = 1;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  g_cs.dmr_seen_on_freq = 1;
  g_cs.last_dmr_sync_ms = now_ms;
}

void dmr_cc_scan_on_t3_cc (dsd_opts * opts, dsd_state * state, uint16_t syscode, uint8_t is_capmax)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || syscode == 0)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  uint8_t was_cc = s->is_cc;
  uint8_t was_confirmed = g_cs.cur_sys_confirmed;
  uint16_t prev_sys = s->syscode;
  uint8_t confirmed_capmax = is_capmax ? 1 : 0;

  if (s->syscode != 0)
  {
    if (syscode == s->syscode)
    {
      g_cs.pending_sys = 0;
      g_cs.pending_sys_hits = 0;
      g_cs.pending_sys_capmax = 0;
      g_cs.cur_sys_confirmed = 1;
    }
    else
    {
      if (cs_can_tune(opts) &&
          ((g_cs.prev_hop_sys != 0 && syscode == g_cs.prev_hop_sys) ||
           cs_syscode_owned_by_other(idx, syscode)))
        return;
      if (g_cs.pending_sys == syscode)
      {
        g_cs.pending_sys_hits++;
        if (is_capmax)
          g_cs.pending_sys_capmax = 1;
      }
      else
      {
        g_cs.pending_sys = syscode;
        g_cs.pending_sys_hits = 1;
        g_cs.pending_sys_capmax = is_capmax ? 1 : 0;
      }
      if (g_cs.pending_sys_hits < 3 || (now_ms - g_cs.tune_time_ms) < 1200)
        return;
      if (g_cs.pending_sys_capmax)
        confirmed_capmax = 1;
      cs_clear_site_discovered_data(s);
      s->checked = 1;
      s->syscode = syscode;
      g_cs.pending_sys = 0;
      g_cs.pending_sys_hits = 0;
      g_cs.pending_sys_capmax = 0;
      g_cs.cur_sys_confirmed = 1;
      g_cs.confirm_time_ms = now_ms;
      g_cs.dwell_cm_full_seen = 0;
      g_cs.dwell_cm_status_hits = 0;
      g_cs.dwell_aloha_hits = 0;
      g_cs.first_nbr_sys = 0;
      g_cs.last_nbr_sys = 0;
      cs_reset_dwell_nbr_hits(idx);
      snprintf(g_cs.pending_log, sizeof(g_cs.pending_log),
               "%s [CC SCAN] Corrected TIII CC: %.6f MHz (%04X -> %04X)%s\n",
               KYEL, (double)s->freq / 1000000.0, (unsigned)prev_sys, (unsigned)syscode, KNRM);
    }
  }
  else
  {
    if (cs_can_tune(opts) &&
        ((g_cs.prev_hop_sys != 0 && syscode == g_cs.prev_hop_sys) ||
         cs_syscode_owned_by_other(idx, syscode)))
      return;
    if (g_cs.pending_sys == syscode)
    {
      g_cs.pending_sys_hits++;
      if (is_capmax)
        g_cs.pending_sys_capmax = 1;
    }
    else
    {
      g_cs.pending_sys = syscode;
      g_cs.pending_sys_hits = 1;
      g_cs.pending_sys_capmax = is_capmax ? 1 : 0;
    }
    if (g_cs.pending_sys_hits < 2)
      return;
    if (g_cs.pending_sys_capmax)
      confirmed_capmax = 1;
    s->syscode = syscode;
    g_cs.pending_sys = 0;
    g_cs.pending_sys_hits = 0;
    g_cs.pending_sys_capmax = 0;
    g_cs.cur_sys_confirmed = 1;
  }

  s->is_cc = 1;
  s->last_seen_ms = now_ms;
  if (confirmed_capmax)
    s->is_capmax = 1;
  if (!was_confirmed)
    g_cs.confirm_time_ms = now_ms;
  if (g_cs.dwell_aloha_hits < 255)
    g_cs.dwell_aloha_hits++;
  if (state->dmr_color_code <= 15)
    s->color_code = state->dmr_color_code;

  g_cs.dmr_seen_on_freq = 1;
  g_cs.cc_seen_on_freq = 1;
  g_cs.last_dmr_sync_ms = now_ms;
  g_cs.mon_cc_total = cs_count_ccs();

  if (s->syscode != 0 && s->syscode != prev_sys)
    cs_cross_link_site(opts, state, idx);

  cs_sync_net_syscodes_to_state(opts, state, s->syscode);

  if (!was_cc)
  {
    snprintf(g_cs.pending_log, sizeof(g_cs.pending_log),
             "%s [CC SCAN] Discovered TIII CC: %.6f MHz (SYS: %04X, CC: %02d)%s\n",
             KGRN, (double)s->freq / 1000000.0, (unsigned)s->syscode,
             (s->color_code >= 0) ? s->color_code : 0, KNRM);
  }
}

void dmr_cc_scan_on_t3_cc_lpcn (dsd_opts * opts, dsd_state * state, uint16_t own_sys, uint16_t lpcn, uint8_t confirmed_own)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || !g_cs.cur_sys_confirmed)
    return;
  if (lpcn == 0 || lpcn >= 0xFFF)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  if (!s->is_cc)
    return;
  if (own_sys != 0 && s->syscode != 0 && own_sys != s->syscode)
    return;
  if (state->dmr_t3_syscode != 0 && s->syscode != 0 && state->dmr_t3_syscode != s->syscode)
    return;
  int unverified_ras = (state->dmr_is_ras == 1 && (state->ras_effective_key == 0 || state->dmr_ras_status == 2));
  if (unverified_ras && s->cc_lpcn != lpcn && !cs_confirm_pending_lpcn(s, lpcn, g_cs.burst_seq))
    return;
  cs_record_cc_lpcn(opts, state, s, lpcn, confirmed_own ? 1 : 0, confirmed_own ? 1 : 0);
}

void dmr_cc_scan_on_t3_grant (dsd_opts * opts, dsd_state * state, uint16_t lpcn, uint32_t tg)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || !g_cs.cur_sys_confirmed)
    return;
  if (lpcn == 0 || lpcn >= 0xFFF)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  if (!s->is_cc)
    return;
  if (state->dmr_t3_syscode != 0 && s->syscode != 0 && state->dmr_t3_syscode != s->syscode)
    return;
  s->last_seen_ms = now_ms;
  if (state->dmr_color_code <= 15)
    s->color_code = state->dmr_color_code;

  int unverified_ras = (state->dmr_is_ras == 1 && (state->ras_effective_key == 0 || state->dmr_ras_status == 2));
  int lpcn_ok = !unverified_ras || cs_confirm_pending_lpcn(s, lpcn, g_cs.burst_seq);
  int tg_ok = (tg != 0) ? (!unverified_ras || cs_confirm_pending_tg(s, tg, g_cs.burst_seq)) : 0;
  if (lpcn_ok)
  {
    cs_add_lpcn(s, lpcn);
    if (tg == 0)
      s->grant_count++;
  }
  if (tg != 0 && lpcn_ok && tg_ok)
  {
    cs_add_tg(s, tg);
    s->grant_count++;
  }
}

void dmr_cc_scan_on_capmax_status (dsd_opts * opts, dsd_state * state, uint8_t is_full)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || !g_cs.cur_sys_confirmed)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  if (!s->is_cc)
    return;
  if (state->dmr_t3_syscode != 0 && s->syscode != 0 && state->dmr_t3_syscode != s->syscode)
    return;

  s->is_capmax = 1;
  s->last_seen_ms = now_ms;
  if (is_full)
    g_cs.dwell_cm_full_seen = 1;
  if (g_cs.dwell_cm_status_hits < 255)
    g_cs.dwell_cm_status_hits++;
}

void dmr_cc_scan_on_t3_neighbor (dsd_opts * opts, dsd_state * state, uint16_t own_sys,
                                  uint16_t nbr_sys, uint16_t nbr_lpcn, uint8_t online)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || !g_cs.cur_sys_confirmed)
    return;
  if (nbr_sys == 0)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  if (!s->is_cc)
    return;
  if (own_sys != 0 && s->syscode != 0 && own_sys != s->syscode)
    return;
  if (state->dmr_t3_syscode != 0 && s->syscode != 0 && state->dmr_t3_syscode != s->syscode)
    return;
  if (nbr_sys == s->syscode || (own_sys != 0 && nbr_sys == own_sys))
    return;

  if (own_sys != 0 && s->syscode == 0)
    s->syscode = own_sys;
  int unverified_ras = (state->dmr_is_ras == 1 && (state->ras_effective_key == 0 || state->dmr_ras_status == 2));
  if (unverified_ras && !cs_confirm_pending_nbr(s, nbr_sys, nbr_lpcn, online, g_cs.burst_seq))
    return;
  int is_new = cs_add_nbr(s, nbr_sys, nbr_lpcn, online);
  if (is_new)
    cs_sync_net_syscodes_to_state(opts, state, s->syscode);

  if (s->is_capmax && g_cs.state == CS_STATE_DISCOVER)
  {
    cs_nbr_t * entry = NULL;
    for (int i = 0; i < s->nbr_count; i++)
    {
      if (s->nbrs[i].syscode == nbr_sys)
      {
        entry = &s->nbrs[i];
        break;
      }
    }
    if (g_cs.first_nbr_sys == 0)
      g_cs.first_nbr_sys = nbr_sys;
    if (is_new)
    {
      if (entry != NULL)
      {
        entry->dwell_hits = 1;
        entry->last_hit_ms = now_ms;
      }
    }
    else
    {
      if (entry != NULL && (nbr_sys != g_cs.last_nbr_sys || (now_ms - entry->last_hit_ms) >= CS_CM_NBR_BURST_GAP_MS))
      {
        if (entry->dwell_hits < 255)
          entry->dwell_hits++;
        entry->last_hit_ms = now_ms;
      }
      if (entry != NULL && entry->dwell_hits >= 2)
      {
        if ((s->nbr_count >= 2 && nbr_sys == g_cs.first_nbr_sys && nbr_sys != g_cs.last_nbr_sys) ||
            (s->nbr_count == 1))
          s->nbr_survey_done = 1;
      }
    }
    g_cs.last_nbr_sys = nbr_sys;
  }

  if (nbr_lpcn != 0 && nbr_lpcn < 0xFFF)
  {
    for (int i = 0; i < g_cs.site_count; i++)
    {
      if (g_cs.sites[i].is_cc && g_cs.sites[i].syscode == nbr_sys)
      {
        if (!unverified_ras || g_cs.sites[i].cc_lpcn == nbr_lpcn ||
            cs_confirm_pending_lpcn(&g_cs.sites[i], nbr_lpcn, g_cs.burst_seq))
          cs_record_cc_lpcn(opts, state, &g_cs.sites[i], nbr_lpcn, 0, 1);
      }
    }
  }
}

void dmr_cc_scan_on_t3_reg_accepted (dsd_opts * opts, dsd_state * state, uint32_t radio_id)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || !g_cs.cur_sys_confirmed)
    return;
  if (radio_id == 0 || radio_id >= 0xFFFEC0)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  if (!s->is_cc || s->is_capmax || s->syscode == 0)
    return;
  if (state->dmr_t3_syscode != 0 && state->dmr_t3_syscode != s->syscode)
    return;
  if (state->dmr_is_ras == 1 && (state->ras_effective_key == 0 || state->dmr_ras_status == 2))
    return;

  for (int i = 0; i < g_cs.reg_count; i++)
  {
    if (g_cs.reg_seen[i].radio_id == radio_id)
    {
      cs_reg_t * r = &g_cs.reg_seen[i];
      if (r->syscode != s->syscode && cs_same_t3_net(r->syscode, s->syscode) &&
          (now_ms - r->last_ms) <= CS_REG_ROAM_WINDOW_MS)
      {
        uint16_t prev_net = 0, prev_site = 0, prev_n = 1;
        uint16_t cur_net = 0, cur_site = 0, cur_n = 1;
        dmr_parse_t3_syscode(r->syscode, &prev_net, &prev_site, &prev_n, NULL, 0);
        dmr_parse_t3_syscode(s->syscode, &cur_net, &cur_site, &cur_n, NULL, 0);
        uint16_t diff = prev_site ^ cur_site;
        if (diff != 0)
        {
          int msb = 0;
          uint16_t tmp = diff;
          while (tmp > 1)
          {
            tmp >>= 1;
            msb++;
          }
          if (msb <= 10 && (r->voted_mask & (1U << msb)) == 0)
          {
            r->voted_mask |= (uint16_t)(1U << msb);
            uint16_t nk = cs_t3_net_key(s->syscode);
            cs_net_bound_t * b = NULL;
            for (int k = 0; k < g_cs.net_bound_count; k++)
            {
              if (g_cs.net_bounds[k].net_key == nk)
              {
                b = &g_cs.net_bounds[k];
                break;
              }
            }
            if (b == NULL && nk != 0 && g_cs.net_bound_count < CS_MAX_NET_BOUNDS)
            {
              b = &g_cs.net_bounds[g_cs.net_bound_count++];
              memset(b, 0, sizeof(*b));
              b->net_key = nk;
              b->max_n = 0xFF;
            }
            if (b != NULL)
            {
              if (b->hits[msb] < 255)
                b->hits[msb]++;
              uint16_t sum = 0;
              uint8_t new_max = b->max_n;
              for (int k = 0; k <= 10; k++)
              {
                sum += b->hits[k];
                if (sum >= CS_REG_BOUND_MIN_HITS)
                {
                  new_max = (uint8_t)k;
                  break;
                }
              }
              if (new_max < b->max_n)
              {
                b->max_n = new_max;
                dmr_refresh_t3_site_parms(opts, state);
              }
            }
          }
        }
      }
      r->syscode = s->syscode;
      r->last_ms = now_ms;
      return;
    }
  }

  int slot;
  if (g_cs.reg_count < CS_MAX_REGS)
  {
    slot = g_cs.reg_count++;
  }
  else
  {
    slot = g_cs.reg_next;
    g_cs.reg_next = (g_cs.reg_next + 1) % CS_MAX_REGS;
  }
  g_cs.reg_seen[slot].radio_id = radio_id;
  g_cs.reg_seen[slot].syscode = s->syscode;
  g_cs.reg_seen[slot].voted_mask = 0;
  g_cs.reg_seen[slot].last_ms = now_ms;
}

void dmr_cc_scan_on_mfid (dsd_opts * opts, dsd_state * state, int mfid)
{
  if (opts == NULL || state == NULL || opts->dmr_cc_scan == 0 || !g_cs.cur_sys_confirmed)
    return;
  if (state->dmr_is_ras == 1 && (state->ras_effective_key == 0 || state->dmr_ras_status == 2))
    return;
  if (mfid <= 0 || mfid == 0x10 || mfid >= 253 || dmr_mfid_name(mfid) == NULL)
    return;

  long long now_ms = cs_now_ms();
  if (!cs_is_settled(opts, now_ms))
    return;

  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return;

  cs_site_t * s = &g_cs.sites[idx];
  if (!s->is_cc || s->is_capmax)
    return;
  if (state->dmr_t3_syscode != 0 && s->syscode != 0 && state->dmr_t3_syscode != s->syscode)
    return;
  s->mfid = mfid;
}

static int cs_is_discovered_syscode (uint16_t syscode)
{
  if (syscode == 0)
    return 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (g_cs.sites[i].is_cc && g_cs.sites[i].syscode == syscode)
      return 1;
  }
  return 0;
}

static uint8_t cs_net_is_capmax (uint16_t syscode)
{
  if (syscode == 0)
    return 0;
  uint16_t target_net = 0, target_site = 0, target_n = 1;
  uint8_t target_model = (uint8_t)((syscode >> 12) & 0x3);
  dmr_parse_t3_syscode(syscode, &target_net, &target_site, &target_n, NULL, 0);

  for (int i = 0; i < g_cs.site_count; i++)
  {
    const cs_site_t * s = &g_cs.sites[i];
    if (!s->is_cc || s->syscode == 0 || !s->is_capmax)
      continue;
    if (((s->syscode >> 12) & 0x3) != target_model)
      continue;
    uint16_t s_net = 0, s_site = 0, s_n = 1;
    dmr_parse_t3_syscode(s->syscode, &s_net, &s_site, &s_n, NULL, 0);
    if (s_net == target_net)
      return 1;
  }
  return 0;
}

uint8_t dmr_cc_scan_net_is_capmax (uint16_t syscode)
{
  if (g_cs.state == CS_STATE_IDLE)
    return 0;
  return cs_net_is_capmax(syscode);
}

int dmr_cc_scan_net_mfid (uint16_t syscode)
{
  if (g_cs.state == CS_STATE_IDLE || syscode == 0)
    return -1;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    const cs_site_t * s = &g_cs.sites[i];
    if (s->is_cc && s->syscode != 0 && s->mfid > 0 && cs_same_t3_net(s->syscode, syscode))
      return s->mfid;
  }
  return -1;
}

uint16_t dmr_cc_scan_net_max_dmrla (uint16_t syscode, uint16_t def_n)
{
  if (g_cs.state == CS_STATE_IDLE || syscode == 0)
    return def_n;
  uint16_t nk = cs_t3_net_key(syscode);
  if (nk == 0)
    return def_n;
  for (int i = 0; i < g_cs.net_bound_count; i++)
  {
    if (g_cs.net_bounds[i].net_key == nk && g_cs.net_bounds[i].max_n < def_n)
      return g_cs.net_bounds[i].max_n;
  }
  return def_n;
}

int dmr_cc_scan_is_settling (const dsd_opts * opts)
{
  if (opts == NULL || opts->dmr_cc_scan == 0)
    return 0;
  if (!cs_is_settled(opts, cs_now_ms()))
    return 1;
  if (cs_can_tune(opts) && g_cs.tune_time_ms != 0 && !g_cs.cur_sys_confirmed)
    return 1;
  return 0;
}

int dmr_cc_scan_accept_syscode (const dsd_opts * opts, const dsd_state * state, uint16_t syscode)
{
  if (opts == NULL || opts->dmr_cc_scan == 0)
    return 1;
  if (syscode == 0)
    return 0;
  if (!cs_is_settled(opts, cs_now_ms()))
    return 0;
  int idx = cs_current_site_idx(opts, state);
  if (idx < 0)
    return 1;
  const cs_site_t * s = &g_cs.sites[idx];
  if (!g_cs.cur_sys_confirmed || s->syscode == 0)
    return 0;
  return (syscode == s->syscode) ? 1 : 0;
}

static void cs_add_unique_raw_site (uint16_t sites[64], int * cnt, uint16_t raw_site)
{
  if (*cnt >= 64)
    return;
  for (int i = 0; i < *cnt; i++)
  {
    if (sites[i] == raw_site)
      return;
  }
  sites[(*cnt)++] = raw_site;
}

static uint16_t cs_effective_t3_n (const dsd_opts * opts, const dsd_state * state,
                                    uint16_t syscode, uint8_t is_capmax)
{
  uint16_t net = 0, site = 0, def_n = 1;
  dmr_parse_t3_syscode(syscode, &net, &site, &def_n, NULL, 0);

  if (opts != NULL && opts->dmr_dmrla_is_set == 1)
    return (opts->dmr_dmrla_n > def_n) ? def_n : opts->dmr_dmrla_n;

  if (is_capmax || cs_net_is_capmax(syscode) ||
      (state != NULL && strcmp(state->dmr_branding, "Motorola") == 0 &&
       cs_same_t3_net((uint16_t)state->dmr_t3_syscode, syscode)))
    return 0;

  uint16_t max_n = dmr_cc_scan_net_max_dmrla(syscode, def_n);
  if (max_n == 0)
    return 0;

  uint16_t seen_sites[64];
  int seen_cnt = 0;
  cs_add_unique_raw_site(seen_sites, &seen_cnt, site);

  for (int i = 0; i < g_cs.site_count; i++)
  {
    const cs_site_t * s = &g_cs.sites[i];
    if (!s->is_cc)
      continue;
    if (cs_same_t3_net(syscode, s->syscode))
    {
      uint16_t s_net = 0, s_site = 0, s_n = 1;
      dmr_parse_t3_syscode(s->syscode, &s_net, &s_site, &s_n, NULL, 0);
      cs_add_unique_raw_site(seen_sites, &seen_cnt, s_site);
    }
    for (int n = 0; n < s->nbr_count; n++)
    {
      uint16_t nbr_sys = s->nbrs[n].syscode;
      if (cs_same_t3_net(syscode, nbr_sys))
      {
        uint16_t n_net = 0, n_site = 0, n_n = 1;
        dmr_parse_t3_syscode(nbr_sys, &n_net, &n_site, &n_n, NULL, 0);
        cs_add_unique_raw_site(seen_sites, &seen_cnt, n_site);
      }
    }
  }

  if (state != NULL && cs_same_t3_net((uint16_t)state->dmr_t3_syscode, syscode))
  {
    for (uint8_t i = 0; i < state->dmr_t3_seen_count; i++)
      cs_add_unique_raw_site(seen_sites, &seen_cnt, state->dmr_t3_seen_sites[i]);
  }

  uint16_t inferred = dmr_infer_t3_n(seen_sites, (uint8_t)seen_cnt, def_n);
  return (inferred > max_n) ? max_n : inferred;
}

static void cs_format_site_id (const dsd_opts * opts, const dsd_state * state,
                               uint16_t syscode, uint8_t is_capmax,
                               char * buf, size_t buf_sz)
{
  if (buf == NULL || buf_sz == 0)
    return;
  if (syscode == 0)
  {
    snprintf(buf, buf_sz, "-");
    return;
  }

  uint16_t net = 0, site = 0, def_n = 1;
  dmr_parse_t3_syscode(syscode, &net, &site, &def_n, NULL, 0);
  uint16_t n = cs_effective_t3_n(opts, state, syscode, is_capmax);

  if (n != 0)
  {
    uint16_t sub_mask = (uint16_t)((1U << n) - 1U);
    snprintf(buf, buf_sz, "%d-%d.%d", net + 1, (site >> n) + 1, (site & sub_mask) + 1);
  }
  else
  {
    snprintf(buf, buf_sz, "%d-%d", net, site);
  }
}

static void cs_format_lpcn_list (const cs_site_t * s, char * buf, size_t buf_sz)
{
  if (buf == NULL || buf_sz == 0)
    return;
  if (s == NULL || s->lpcn_count == 0)
  {
    snprintf(buf, buf_sz, "-");
    return;
  }
  size_t pos = 0;
  buf[0] = '\0';
  for (int i = 0; i < s->lpcn_count && pos + 10 < buf_sz; i++)
  {
    int n = snprintf(buf + pos, buf_sz - pos, "%s%u%s",
                     (i > 0) ? ", " : "",
                     (unsigned)s->seen_lpcns[i],
                     (s->seen_lpcns[i] == s->cc_lpcn && s->cc_lpcn != 0) ? "*" : "");
    if (n <= 0)
      break;
    pos += (size_t)n;
  }
}

static void cs_format_nbr_list (const cs_site_t * s, char * buf, size_t buf_sz)
{
  if (buf == NULL || buf_sz == 0)
    return;
  if (s == NULL || s->nbr_count == 0)
  {
    snprintf(buf, buf_sz, "-");
    return;
  }
  size_t pos = 0;
  buf[0] = '\0';
  for (int i = 0; i < s->nbr_count && pos + 20 < buf_sz; i++)
  {
    int n;
    if (s->nbrs[i].lpcn != 0)
      n = snprintf(buf + pos, buf_sz - pos, "%s%X(%u)%s",
                   (i > 0) ? "," : "",
                   (unsigned)s->nbrs[i].syscode, (unsigned)s->nbrs[i].lpcn,
                   s->nbrs[i].online ? "" : "!");
    else
      n = snprintf(buf + pos, buf_sz - pos, "%s%X%s",
                   (i > 0) ? "," : "",
                   (unsigned)s->nbrs[i].syscode,
                   s->nbrs[i].online ? "" : "!");
    if (n <= 0)
      break;
    pos += (size_t)n;
  }
}

static void cs_collect_unheard_nbrs (cs_nbr_t out_nbrs[CS_MAX_NBRS * 2], int * out_cnt)
{
  int cnt = 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (!g_cs.sites[i].is_cc)
      continue;
    for (int n = 0; n < g_cs.sites[i].nbr_count; n++)
    {
      uint16_t nsys = g_cs.sites[i].nbrs[n].syscode;
      if (cs_is_discovered_syscode(nsys))
        continue;
      int found = 0;
      for (int k = 0; k < cnt; k++)
      {
        if (out_nbrs[k].syscode == nsys)
        {
          if (g_cs.sites[i].nbrs[n].lpcn != 0)
            out_nbrs[k].lpcn = g_cs.sites[i].nbrs[n].lpcn;
          out_nbrs[k].online |= g_cs.sites[i].nbrs[n].online;
          found = 1;
          break;
        }
      }
      if (!found && cnt < CS_MAX_NBRS * 2)
        out_nbrs[cnt++] = g_cs.sites[i].nbrs[n];
    }
  }
  for (int i = 1; i < cnt; i++)
  {
    cs_nbr_t key = out_nbrs[i];
    int j = i - 1;
    while (j >= 0 && out_nbrs[j].syscode > key.syscode)
    {
      out_nbrs[j + 1] = out_nbrs[j];
      j--;
    }
    out_nbrs[j + 1] = key;
  }
  *out_cnt = cnt;
}

static int cs_unheard_nbr_is_oor (const dsd_opts * opts, const dsd_state * state, const cs_nbr_t * nbr)
{
  if (opts == NULL || nbr == NULL || nbr->lpcn == 0 || nbr->lpcn >= 0xFFF)
    return 0;

  int matched = 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    const cs_site_t * s = &g_cs.sites[i];
    if (s->freq <= 0)
      continue;
    if (s->is_cc && s->syscode != 0 && s->syscode != nbr->syscode)
      continue;
    if (s->csv_ch == (int)nbr->lpcn)
    {
      matched = 1;
      if (!cs_freq_is_oor(opts, s->freq))
        return 0;
    }
  }
  if (matched)
    return 1;

  if (state != NULL)
  {
    long int f = state->trunk_chan_map[nbr->lpcn];
    if (f > 0)
    {
      int idx = cs_find_by_freq(f);
      if (idx >= 0 && g_cs.sites[idx].is_cc && g_cs.sites[idx].syscode != 0 &&
          g_cs.sites[idx].syscode != nbr->syscode)
        return 0;
      return cs_freq_is_oor(opts, f);
    }
  }
  return 0;
}

void dmr_cc_scan_print_status_bar (dsd_opts * opts, dsd_state * state)
{
  if (opts == NULL || opts->dmr_cc_scan == 0)
    return;

  cs_update_status_text();
  cs_update_snr_from_spyserver(opts);
  int oor_cnt = 0;
  for (int i = 0; i < g_cs.site_count; i++)
  {
    if (cs_freq_is_oor(opts, g_cs.sites[i].freq))
      oor_cnt++;
  }
  int cur_oor = cs_freq_is_oor(opts, g_cs.cur_tuned_freq);
  int cc_cnt = cs_count_ccs();
  const char * cc_lbl = (cc_cnt == 1) ? "CC" : "CCs";
  attron(COLOR_PAIR(4));
  if (g_cs.state == CS_STATE_DISCOVER && g_cs.site_count > 0 && (cur_oor || oor_cnt > 0))
  {
    double mhz = (g_cs.cur_tuned_freq > 0) ? ((double)g_cs.cur_tuned_freq / 1000000.0) : 0.0;
    printw("| CC Scan: Discovering %d/%d (%.6f MHz", cs_count_checked(), g_cs.site_count, mhz);
    if (cur_oor)
      printw(" (OOR)");
    printw(", %d %s", cc_cnt, cc_lbl);
    if (oor_cnt > 0)
      printw(", %d OOR", oor_cnt);
    printw(")\n");
  }
  else if (g_cs.state == CS_STATE_MONITOR && oor_cnt > 0)
  {
    printw("| CC Scan: Monitoring %d %s (%d OOR)\n", cc_cnt, cc_lbl, oor_cnt);
  }
  else
  {
    printw("| CC Scan: %s\n", g_cs.status_text);
  }

  int order[CS_MAX_FREQS];
  int cc_shown = cs_collect_sorted_ccs(order);

  int spy_offline = 0;
#ifdef USE_RTLSDR
  if (opts->audio_in_type == 3 && opts->spyserver_enabled == 1 &&
      spyserver_get_error(NULL, 0, NULL, NULL) != 0)
    spy_offline = 1;
#endif

  for (int k = 0; k < cc_shown; k++)
  {
    int idx = order[k];
    cs_site_t * s = &g_cs.sites[idx];
    char site_buf[32];

    cs_format_site_id(opts, state, s->syscode, s->is_capmax, site_buf, sizeof(site_buf));

    int is_cur = (!spy_offline && idx == g_cs.cur_idx);
    attroff(COLOR_PAIR(3));
    attroff(COLOR_PAIR(6));
    attron(COLOR_PAIR(4));
    printw("|");
    int is_oor = cs_freq_is_oor(opts, s->freq);
    char line_buf[128];
    int len;
    int col;
    if (is_oor)
    {
      len = snprintf(line_buf, sizeof(line_buf), "  %cSite %s; %.6f MHz ",
                     is_cur ? '>' : ' ',
                     site_buf,
                     (double)s->freq / 1000000.0);
      if (len < 0)
        len = 0;
      else if (len >= (int)sizeof(line_buf))
        len = (int)sizeof(line_buf) - 1;
      printw("%s", line_buf);
      attroff(COLOR_PAIR(4));
      attron(COLOR_PAIR(2));
      printw("(OOR)");
      attroff(COLOR_PAIR(2));
      attron(COLOR_PAIR(4));
      printw("; LPCN:");
      col = 1 + len + 5 + 7;
    }
    else
    {
      if (s->snr_db >= 0)
      {
        len = snprintf(line_buf, sizeof(line_buf), "  %cSite %s; %.6f MHz (%ddB); LPCN:",
                       is_cur ? '>' : ' ',
                       site_buf,
                       (double)s->freq / 1000000.0,
                       s->snr_db);
      }
      else
      {
        len = snprintf(line_buf, sizeof(line_buf), "  %cSite %s; %.6f MHz; LPCN:",
                       is_cur ? '>' : ' ',
                       site_buf,
                       (double)s->freq / 1000000.0);
      }
      if (len < 0)
        len = 0;
      else if (len >= (int)sizeof(line_buf))
        len = (int)sizeof(line_buf) - 1;
      col = 1 + len;
      printw("%s", line_buf);
    }
    int line = 1;
    if (s->lpcn_count == 0)
    {
      printw(" -");
      col += 2;
    }
    else
    {
      for (int i = 0; i < s->lpcn_count; i++)
      {
        char lpcn_item[12];
        snprintf(lpcn_item, sizeof(lpcn_item), "%u%s",
                 (unsigned)s->seen_lpcns[i],
                 (s->seen_lpcns[i] == s->cc_lpcn && s->cc_lpcn != 0) ? "*" : "");
        int item_len = (int)strlen(lpcn_item);
        if (i == 0)
        {
          printw(" %s", lpcn_item);
          col += 1 + item_len;
        }
        else if (col + 2 + item_len > 78)
        {
          printw(",\n|    %s", lpcn_item);
          col = 5 + item_len;
          line++;
        }
        else
        {
          printw(", %s", lpcn_item);
          col += 2 + item_len;
        }
      }
    }
    if (s->tg_count > 0)
    {
      char first_tg[16];
      dmr_format_id(opts, s->seen_tgs[0], first_tg, sizeof(first_tg), 0);
      int first_len = (int)strlen(first_tg);
      if (col + 7 + first_len > 78)
      {
        printw(";\n|    TGs:");
        col = 9;
        line++;
      }
      else
      {
        printw("; TGs:");
        col += 6;
      }
      int shown_tgs = 0;
      for (int t = 0; t < s->tg_count; t++)
      {
        char tg_item[16];
        dmr_format_id(opts, s->seen_tgs[t], tg_item, sizeof(tg_item), 0);
        int item_len = (int)strlen(tg_item);
        int sep_len = (t == 0) ? 1 : 2;
        int rem_after = s->tg_count - (t + 1);
        int reserve = 0;
        if (rem_after > 0)
        {
          char more_peek[24];
          snprintf(more_peek, sizeof(more_peek), " (+%d more)", rem_after);
          reserve = (int)strlen(more_peek);
        }

        if (t == 0)
        {
          printw(" %s", tg_item);
          col += 1 + item_len;
          shown_tgs++;
        }
        else if (line < CS_UI_MAX_SITE_LINES)
        {
          if (col + sep_len + item_len > 78)
          {
            printw(",\n|    %s", tg_item);
            col = 5 + item_len;
            line++;
          }
          else
          {
            printw(", %s", tg_item);
            col += sep_len + item_len;
          }
          shown_tgs++;
        }
        else if (col + sep_len + item_len + reserve <= 78)
        {
          printw(", %s", tg_item);
          col += sep_len + item_len;
          shown_tgs++;
        }
        else
        {
          break;
        }
      }
      if (s->tg_count > shown_tgs)
      {
        printw(" (+%d more)", s->tg_count - shown_tgs);
      }
    }
    printw("\n");
  }

  if (cc_shown == 0 && g_cs.site_count > 0)
  {
    attron(COLOR_PAIR(4));
    printw("|  Scanning %d frequencies for DMR Tier III / CapMax control channels...\n", g_cs.site_count);
  }

  cs_nbr_t unheard[CS_MAX_NBRS * 2];
  int unheard_cnt = 0;
  cs_collect_unheard_nbrs(unheard, &unheard_cnt);
  if (unheard_cnt > 0)
  {
    attroff(COLOR_PAIR(3));
    attroff(COLOR_PAIR(6));
    attron(COLOR_PAIR(4));
    printw("|  Unheard site%s: ", (unheard_cnt == 1) ? "" : "s");
    int col = (unheard_cnt == 1) ? 17 : 18;
    for (int k = 0; k < unheard_cnt; k++)
    {
      char site_buf[32];
      char detail_buf[48];
      char item_buf[80];
      cs_format_site_id(opts, state, unheard[k].syscode,
                        cs_net_is_capmax(unheard[k].syscode),
                        site_buf, sizeof(site_buf));
      int nbr_oor = cs_unheard_nbr_is_oor(opts, state, &unheard[k]);
      size_t dpos = 0;
      detail_buf[0] = '\0';
      if (unheard[k].lpcn != 0)
        dpos += (size_t)snprintf(detail_buf + dpos, sizeof(detail_buf) - dpos,
                                 "LPCN %u", (unsigned)unheard[k].lpcn);
      if (!unheard[k].online && dpos < sizeof(detail_buf))
        dpos += (size_t)snprintf(detail_buf + dpos, sizeof(detail_buf) - dpos,
                                 "%sOffline", (dpos > 0) ? ", " : "");
      if (nbr_oor && dpos < sizeof(detail_buf))
        snprintf(detail_buf + dpos, sizeof(detail_buf) - dpos,
                 "%sOOR", (dpos > 0) ? ", " : "");
      if (detail_buf[0] != '\0')
        snprintf(item_buf, sizeof(item_buf), "%s (%s)", site_buf, detail_buf);
      else
        snprintf(item_buf, sizeof(item_buf), "%s", site_buf);

      int item_len = (int)strlen(item_buf);
      if (k == 0)
      {
        printw("%s", item_buf);
        col += item_len;
      }
      else if (col + 2 + item_len > 78)
      {
        printw(",\n|    %s", item_buf);
        col = 5 + item_len;
      }
      else
      {
        printw(", %s", item_buf);
        col += 2 + item_len;
      }
    }
    printw("\n");
  }
  attroff(COLOR_PAIR(3));
  attroff(COLOR_PAIR(6));
  attron(COLOR_PAIR(4));
}

void dmr_cc_scan_print_summary (const dsd_opts * opts)
{
  cs_flush_pending_log();
  int order[CS_MAX_FREQS];
  int cc_cnt = cs_collect_sorted_ccs(order);
  fprintf(stderr, "\n==================== DMR CC SCAN NETWORK SUMMARY (%d CCs) ====================\n", cc_cnt);
  for (int k = 0; k < cc_cnt; k++)
  {
    cs_site_t * s = &g_cs.sites[order[k]];
    char lpcn_buf[128];
    char nbr_buf[160];
    char dcc_buf[8];
    cs_format_lpcn_list(s, lpcn_buf, sizeof(lpcn_buf));
    cs_format_nbr_list(s, nbr_buf, sizeof(nbr_buf));
    if (s->color_code >= 0)
      snprintf(dcc_buf, sizeof(dcc_buf), "%02d", s->color_code);
    else
      snprintf(dcc_buf, sizeof(dcc_buf), "--");

    fprintf(stderr, " SYS %04X | %.6f MHz | DCC:%s",
            (unsigned)s->syscode, (double)s->freq / 1000000.0, dcc_buf);
    if (s->snr_db >= 0)
      fprintf(stderr, " | SNR:%ddB", s->snr_db);
    fprintf(stderr, " | CC_LPCN:");
    if (s->cc_lpcn != 0)
      fprintf(stderr, "%u", (unsigned)s->cc_lpcn);
    else
      fprintf(stderr, "-");
    fprintf(stderr, " | Seen LPCNs:[%s] | Adjacent Sites:[%s] | Grants:%u | TGs:[",
            lpcn_buf, nbr_buf, (unsigned)s->grant_count);
    if (s->tg_count == 0)
    {
      fprintf(stderr, "-");
    }
    else
    {
      for (int t = 0; t < s->tg_count; t++)
      {
        char tg_s[16];
        fprintf(stderr, "%s%s", (t > 0) ? ", " : "",
                dmr_format_id(opts, s->seen_tgs[t], tg_s, sizeof(tg_s), 0));
      }
    }
    fprintf(stderr, "]\n");
  }

  cs_nbr_t unheard[CS_MAX_NBRS * 2];
  int unheard_cnt = 0;
  cs_collect_unheard_nbrs(unheard, &unheard_cnt);
  if (unheard_cnt > 0)
  {
    fprintf(stderr, " Unheard sites:");
    for (int k = 0; k < unheard_cnt; k++)
    {
      if (unheard[k].lpcn != 0)
        fprintf(stderr, " SYS %04X (CC LPCN:%u, %s)",
                (unsigned)unheard[k].syscode, (unsigned)unheard[k].lpcn,
                unheard[k].online ? "Online" : "Offline");
      else
        fprintf(stderr, " SYS %04X (CC LPCN:-, %s)",
                (unsigned)unheard[k].syscode,
                unheard[k].online ? "Online" : "Offline");
    }
    fprintf(stderr, "\n");
  }
  fprintf(stderr, "==============================================================================\n");
}
