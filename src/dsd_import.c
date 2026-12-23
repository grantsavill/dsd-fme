

#include "dsd.h"
#define BSIZE 999

int csvGroupImport(dsd_opts * opts, dsd_state * state)
{
  char filename[1024] = "filename.csv";
  sprintf (filename, "%s", opts->group_in_file);

  char buffer[BSIZE];
  FILE * fp;
  fp = fopen(filename, "r");

  if (fp == NULL)
  {
    printf("Unable to open group file '%s'\n", filename);
    exit(1);
  }

  int row_count = 0;
  int field_count = 0;

  unsigned int i = 0;
  while (fgets(buffer, BSIZE, fp))
  {

    field_count = 0;
    row_count++;
    if (row_count == 1)
      continue; //don't want labels
    if (buffer[0] == '\n' || buffer[0] == '\r' || buffer[0] == '\0')
      continue;
    char * field = strtok(buffer, ","); //seperate by comma
    while (field)
    {

      if (field_count == 0)
      {
        //group_number = atol(field);
        state->group_array[i].groupNumber = atol(field);
        fprintf (stderr, "%ld, ", state->group_array[i].groupNumber);
      }
      else if (field_count == 1)
      {
        // strcpy(state->group_array[i].groupMode, field);
        strncpy(state->group_array[i].groupMode, field, 2); //only copy two letters max A, B, D, DE
        state->group_array[i].groupMode[2] = '\0';
        size_t mlen = strlen(state->group_array[i].groupMode);
        while (mlen > 0 && (state->group_array[i].groupMode[mlen-1] == '\n' || state->group_array[i].groupMode[mlen-1] == '\r'))
          state->group_array[i].groupMode[--mlen] = '\0';
        fprintf (stderr, "%s, ", state->group_array[i].groupMode);
      }
      else if (field_count == 2)
      {
        // strcpy(state->group_array[i].groupName, field);
        strncpy(state->group_array[i].groupName, field, 98); //this should also fix potential issues observed in past when there is no comma after the name
        state->group_array[i].groupName[98] = '\0';

        uint16_t len = strlen((const char*)state->group_array[i].groupName);

        //remove any potential linebreaks at this point
        while (len > 0 && (state->group_array[i].groupName[len-1] == '\n' || state->group_array[i].groupName[len-1] == '\r'))
          state->group_array[i].groupName[--len] = '\0';

        fprintf (stderr, "%s ", state->group_array[i].groupName);
      }

      field = strtok(NULL, ",");
      field_count++;
    }

    fprintf (stderr, "\n");

    i++;
    state->group_tally++;

  }
  fclose(fp);
  return 0;
}

//LCN import for EDACS, migrated to channel map (channel map does both)
int csvLCNImport(dsd_opts * opts, dsd_state * state)
{
  char filename[1024] = "filename.csv";
  sprintf (filename, "%s", opts->lcn_in_file);
  //filename[1023] = '\0'; //necessary?
  char buffer[BSIZE];
  FILE * fp;
  fp = fopen(filename, "r");
  if (fp == NULL) {
    printf("Unable to open lcn file '%s'\n", filename);
    //have this return -1 and handle it inside of main
    exit(1);
  }
  int row_count = 0;
  int field_count = 0;

  while (fgets(buffer, BSIZE, fp)) {
    field_count = 0;
    row_count++;
    if (row_count == 1)
      continue; //don't want labels
    char * cursor = buffer;
    char * field = NULL;
    while (cursor != NULL) {
      field = cursor;
      char * comma = strchr(cursor, ',');
      if (comma != NULL)
      {
        *comma = '\0';
        cursor = comma + 1;
      }
      else
      {
        cursor = NULL;
      }

      state->trunk_lcn_freq[field_count] = atol (field);
      state->lcn_freq_count++; //keep tally of number of Frequencies imported
      fprintf (stderr, "LCN [%d] [%ld]", field_count+1, state->trunk_lcn_freq[field_count]);
      fprintf (stderr, "\n");


      field_count++;
    }
    fprintf (stderr, "LCN Count %d\n", state->lcn_freq_count);

  }
  fclose(fp);
  return 0;
}

static dsd_opts * g_trunk_opts = NULL;
static dsd_state * g_trunk_state = NULL;
static int g_trunk_lcn_cc[LCN_MAX];
static int g_trunk_lcn_nac[LCN_MAX];
static char g_trunk_lcn_label[LCN_MAX][32];
static char g_trunk_lcn_desc[LCN_MAX][48];
static int g_trunk_chan_cc[0xFFFF];
static int g_trunk_chan_nac[0xFFFF];
static int g_trunk_has_access_codes = 0;
static int g_trunk_access_inited = 0;
static long int g_trunk_cur_freq = 0;
static time_t g_trunk_last_poll = 0;
static int g_trunk_prev_cc = -1;
static int g_trunk_retune_bursts = 0;
static time_t g_trunk_retune_time = 0;
static time_t g_trunk_manual_tune_time = 0;
static int    g_trunk_manual_tune_bursts = 0;
static long int g_trunk_cap_plus_cc_freq = 0;
static int g_t3_cc_lpcn = 0;
static int g_t3_vc_lpcn = 0;
static int g_cap_plus_cur_lsn = 0;

void trunk_set_t3_cc_lpcn(int lpcn)
{
  if (lpcn == 0)
    g_t3_cc_lpcn = 0;
  else if (lpcn > 0 && lpcn < 0xFFF)
    g_t3_cc_lpcn = lpcn;
}

void trunk_set_t3_vc_lpcn(int lpcn)
{
  g_t3_vc_lpcn = (lpcn > 0 && lpcn < 0xFFF) ? lpcn : 0;
}

int trunk_get_t3_vc_lpcn(void)
{
  return g_t3_vc_lpcn;
}

void trunk_set_cap_plus_cur_lsn(int lsn)
{
  g_cap_plus_cur_lsn = (lsn > 0 && lsn <= 32) ? lsn : 0;
}

void trunk_reset_dmr_channel_state(void)
{
  g_t3_cc_lpcn = 0;
  g_t3_vc_lpcn = 0;
  g_cap_plus_cur_lsn = 0;
}

static void trunk_ensure_access_arrays_inited(void)
{
  if (!g_trunk_access_inited)
  {
    memset(g_trunk_lcn_cc, -1, sizeof(g_trunk_lcn_cc));
    memset(g_trunk_lcn_nac, -1, sizeof(g_trunk_lcn_nac));
    memset(g_trunk_chan_cc, -1, sizeof(g_trunk_chan_cc));
    memset(g_trunk_chan_nac, -1, sizeof(g_trunk_chan_nac));
    g_trunk_has_access_codes = 0;
    g_trunk_access_inited = 1;
  }
}

void trunk_set_chan_access_code(long int chan_num, int cc_val)
{
  trunk_ensure_access_arrays_inited();
  if (chan_num <= 0 || chan_num >= 0xFFFF)
    return;
  if (cc_val >= 0 && cc_val <= 63)
  {
    g_trunk_chan_cc[chan_num] = cc_val;
    g_trunk_has_access_codes = 1;
  }
}

static void trunk_apply_access_values(dsd_opts * opts, dsd_state * state, int cc_val, int nac_val)
{
  if (opts == NULL || state == NULL || g_trunk_has_access_codes == 0)
    return;

  if (opts->frame_dmr == 1)
  {
    opts->dmr_cc_filter = (cc_val >= 0 && cc_val <= 15) ? cc_val : -1;
  }
  if (opts->frame_nxdn48 == 1 || opts->frame_nxdn96 == 1)
  {
    opts->nxdn_ran_filter = (cc_val >= 0 && cc_val <= 63) ? cc_val : -1;
  }
  if (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1)
  {
    opts->p25_nac_filter = (nac_val >= 0 && nac_val <= 0xFFF) ? nac_val : -1;
    if (opts->frame_p25p2 == 1 && state->p2_hardset == 0 && nac_val >= 0 && nac_val <= 0xFFF)
    {
      state->p2_cc = (unsigned long long int)nac_val;
    }
  }
}

static int trunk_lookup_freq_access(dsd_opts * opts, dsd_state * state, long int freq)
{
  if (opts == NULL || state == NULL || g_trunk_has_access_codes == 0 || freq <= 0)
    return 0;

  for (int i = 0; i < state->lcn_freq_count && i < LCN_MAX; i++)
  {
    if (state->trunk_lcn_freq[i] == freq)
    {
      trunk_apply_access_values(opts, state, g_trunk_lcn_cc[i], g_trunk_lcn_nac[i]);
      return 1;
    }
  }

  for (int ch = 0; ch < 0xFFFF; ch++)
  {
    if (state->trunk_chan_map[ch] == freq)
    {
      trunk_apply_access_values(opts, state, g_trunk_chan_cc[ch], g_trunk_chan_nac[ch]);
      return 1;
    }
  }
  return 0;
}

int trunk_is_imported_freq(dsd_state * state, long int freq)
{
  if (state == NULL || freq <= 0)
    return 0;
  for (int i = 0; i < state->lcn_freq_count && i < LCN_MAX; i++)
  {
    if (state->trunk_lcn_freq[i] == freq)
      return 1;
  }
  for (int ch = 0; ch < 0xFFFF; ch++)
  {
    if (state->trunk_chan_map[ch] == freq)
      return 1;
  }
  return 0;
}

static long int trunk_first_imported_freq(dsd_state * state)
{
  if (state == NULL)
    return 0;
  for (int i = 0; i < state->lcn_freq_count && i < LCN_MAX; i++)
  {
    if (state->trunk_lcn_freq[i] > 0)
      return state->trunk_lcn_freq[i];
  }
  for (int ch = 0; ch < 0xFFFF; ch++)
  {
    if (state->trunk_chan_map[ch] > 0)
      return state->trunk_chan_map[ch];
  }
  return 0;
}

void trunk_update_filter_for_freq(long int freq)
{
  ambe_hw_release_lock();
  int had_prev_freq = 0;
  int prev_cc = -1;
  if (freq > 0)
  {
    if (freq != g_trunk_cur_freq)
    {
      if (g_trunk_cur_freq != 0)
      {
        had_prev_freq = 1;
        if (g_trunk_state != NULL && g_trunk_state->dmr_color_code <= 15)
          prev_cc = (int)g_trunk_state->dmr_color_code;
        else if (g_trunk_opts != NULL && g_trunk_opts->dmr_cc_filter >= 0 && g_trunk_opts->dmr_cc_filter <= 15)
          prev_cc = g_trunk_opts->dmr_cc_filter;
      }
      g_t3_vc_lpcn = 0;
      g_cap_plus_cur_lsn = 0;
      if (g_trunk_state != NULL)
      {
        g_trunk_state->color_code_ok = 0;
        g_trunk_state->dmr_unconfirmed_sync = 0;
        g_trunk_state->dmr_color_code = 16;
        g_trunk_state->nxdn_last_ran = -1;
        g_trunk_state->dmr_cach_counter = 0;
        memset(g_trunk_state->dmr_cach_fragment, 1, sizeof(g_trunk_state->dmr_cach_fragment));
        analog_subaudible_reset(g_trunk_state);
      }
    }
    g_trunk_cur_freq = freq;
    g_trunk_last_poll = time(NULL);
    g_trunk_manual_tune_time = 0;
    g_trunk_manual_tune_bursts = 0;
  }
  trunk_lookup_freq_access(g_trunk_opts, g_trunk_state, freq);
  if (had_prev_freq)
  {
    if (prev_cc >= 0 && (g_trunk_opts == NULL || g_trunk_opts->dmr_cc_filter < 0 || prev_cc != g_trunk_opts->dmr_cc_filter))
      g_trunk_prev_cc = prev_cc;
    else if (prev_cc < 0)
      g_trunk_prev_cc = -2;
    else
      g_trunk_prev_cc = -1;
    g_trunk_retune_bursts = 25;
    g_trunk_retune_time = time(NULL);
  }
}

int trunk_is_stale_retune_burst(int cc)
{
  if (g_trunk_retune_bursts <= 0)
    return 0;
  if ((time(NULL) - g_trunk_retune_time) > 2)
  {
    g_trunk_retune_bursts = 0;
    g_trunk_prev_cc = -1;
    return 0;
  }
  if (cc < 0 ||
      (g_trunk_prev_cc >= 0 && cc == g_trunk_prev_cc) ||
      (g_trunk_prev_cc == -2 && g_trunk_opts != NULL &&
       g_trunk_opts->dmr_cc_filter >= 0 && g_trunk_opts->dmr_cc_filter <= 15 &&
       cc != g_trunk_opts->dmr_cc_filter))
  {
    g_trunk_retune_bursts--;
    return 1;
  }
  g_trunk_retune_bursts = 0;
  g_trunk_prev_cc = -1;
  return 0;
}

void trunk_check_rigctl_freq(dsd_opts * opts, dsd_state * state)
{
  (void)trunk_get_current_freq(opts, state);
}

void trunk_init_access_code_lookup(dsd_opts * opts, dsd_state * state)
{
  trunk_ensure_access_arrays_inited();
  scanner_reset_logged_freq();
  g_trunk_opts = opts;
  g_trunk_state = state;
  if (opts == NULL || state == NULL)
    return;

  long int init_freq = 0;
  if (opts->use_rigctl == 1 && opts->rigctl_sockfd != 0)
  {
    init_freq = GetCurrentFreq(opts->rigctl_sockfd);
  }
  else if (opts->audio_in_type == 3 && opts->rtlsdr_center_freq != 0)
  {
    init_freq = (long int)opts->rtlsdr_center_freq;
  }

  int auto_tune_mode = (opts->p25_trunk == 1 || opts->scanner_mode == 1 ||
                        opts->dmr_cc_scan == 1 || opts->dmr_lcn_finder == 1);

  long int first_freq = trunk_first_imported_freq(state);
  long int target_freq = 0;
  if (first_freq > 0)
  {
    if (auto_tune_mode)
      target_freq = (opts->dmr_cc_scan == 1 || !trunk_is_imported_freq(state, init_freq)) ? first_freq : init_freq;
    else if (init_freq == 0)
      target_freq = first_freq;
  }

  if (target_freq > 0)
  {
    if (opts->use_rigctl == 1 && opts->rigctl_sockfd != 0)
    {
      if (opts->setmod_bw != 0)
        SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
      if (init_freq > 0 && labs(init_freq - target_freq) <= 500)
      {
        SetFreqNoFilter(opts->rigctl_sockfd, target_freq + 12500);
        usleep(50000);
      }
      SetFreq(opts->rigctl_sockfd, target_freq);
      if (opts->scanner_mode == 0)
        fprintf(stderr, "Tuning to Frequency: %.06lf MHz\n", (double)target_freq / 1000000);
      init_freq = target_freq;
      if (labs(target_freq - first_freq) <= 500)
        state->lcn_freq_roll = (state->lcn_freq_count > 1) ? 1 : 0;
      g_trunk_prev_cc = -2;
      g_trunk_retune_bursts = 25;
      g_trunk_retune_time = time(NULL);
    }
    else if (opts->audio_in_type == 3 && (opts->dmr_cc_scan == 1 || target_freq != init_freq))
    {
      opts->rtlsdr_center_freq = (uint32_t)target_freq;
      #ifdef USE_RTLSDR
      if (opts->rtl_started == 1)
        rtl_dev_tune(opts, target_freq);
      #endif
      if (opts->scanner_mode == 0)
        fprintf(stderr, "Tuning to Frequency: %.06lf MHz\n", (double)target_freq / 1000000);
      init_freq = target_freq;
      if (labs(target_freq - first_freq) <= 500)
        state->lcn_freq_roll = (state->lcn_freq_count > 1) ? 1 : 0;
      g_trunk_prev_cc = -2;
      g_trunk_retune_bursts = 25;
      g_trunk_retune_time = time(NULL);
    }
  }

  if (init_freq > 0)
  {
    g_trunk_cur_freq = init_freq;
    g_trunk_last_poll = time(NULL);
  }

  if (g_trunk_has_access_codes == 0)
    return;

  if (trunk_lookup_freq_access(opts, state, init_freq))
    return;

  // If no explicit CLI filter was set yet, initialize from the first imported channel in the CSV
  if ((auto_tune_mode || init_freq == 0) &&
      state->lcn_freq_count > 0 &&
      opts->dmr_cc_filter == -1 && opts->nxdn_ran_filter == -1 && opts->p25_nac_filter == -1)
  {
    trunk_apply_access_values(opts, state, g_trunk_lcn_cc[0], g_trunk_lcn_nac[0]);
  }
}

long int trunk_get_current_freq(dsd_opts * opts, dsd_state * state)
{
  if (opts != NULL && opts->p25_trunk == 1 && opts->p25_is_tuned == 1 && state != NULL && state->p25_vc_freq[0] != 0)
    return state->p25_vc_freq[0];
  if (opts != NULL && opts->use_rigctl == 1 && opts->rigctl_sockfd != 0 &&
      (opts->p25_is_tuned == 0 || opts->p25_trunk == 0 || (state != NULL && state->dmr_rest_channel != -1)) &&
      opts->scanner_mode == 0 && opts->dmr_cc_scan == 0)
  {
    time_t now = time(NULL);
    if (g_trunk_cur_freq == 0 || (now - g_trunk_last_poll) >= 1)
    {
      g_trunk_last_poll = now;
      long int f = GetCurrentFreq(opts->rigctl_sockfd);
      if (f > 0 && f != g_trunk_cur_freq)
      {
        g_trunk_cur_freq = f;
        g_trunk_manual_tune_time = now;
        g_trunk_manual_tune_bursts = 25;
        int saved_cc_lpcn = g_t3_cc_lpcn;
        if (opts->p25_trunk == 1 && state != NULL && state->p25_cc_freq != 0)
        {
          if (state->dmr_rest_channel > 0 || strcmp(state->dmr_branding_sub, "Cap+ ") == 0)
            g_trunk_cap_plus_cc_freq = state->p25_cc_freq;
          else if (state->dmr_t3_syscode != 0)
            g_trunk_cap_plus_cc_freq = 0;
        }
        else
        {
          g_trunk_cap_plus_cc_freq = 0;
        }
        trunk_reset_dmr_channel_state();
        if (opts->p25_trunk == 1 && state != NULL && state->p25_cc_freq != 0)
          g_t3_cc_lpcn = saved_cc_lpcn;
        if (state != NULL)
        {
          state->dmr_rest_channel = -1;
          state->dmr_mfid = -1;
          state->dmr_t3_syscode = 0;
          state->dmr_neighbor_count = 0;
          dmr_active_channel_clear(state);
          dmr_known_channels_clear(state);
          state->dmr_t3_aloha_valid = 0;
          state->dmr_t3_aloha_syscode = 0;
          state->dmr_t3_aloha_par[0] = 0;
          state->dmr_t3_aloha_par[1] = 0;
          state->dmr_t3_aloha_mask[0] = 0;
          state->dmr_t3_aloha_mask[1] = 0;
          state->dmr_t3_aloha_slot_time[0] = 0;
          state->dmr_t3_aloha_slot_time[1] = 0;
          if (opts->p25_trunk == 0)
            state->p25_cc_freq = 0;
          state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
          state->dmr_branding[0] = 0;
          state->dmr_branding_sub[0] = 0;
          state->dmr_site_parms[0] = 0;
          state->dmr_is_ras = 0;
          state->dmr_ras_status = 0;
          state->color_code_ok = 0;
          state->dmr_unconfirmed_sync = 0;
          state->dmr_color_code = 16;
          state->nxdn_last_ran = -1;
        }
        trunk_lookup_freq_access(opts, state, f);
      }
    }
  }
  if (g_trunk_cur_freq > 0)
    return g_trunk_cur_freq;
  if (opts != NULL && opts->audio_in_type == 3 && opts->rtlsdr_center_freq != 0)
    return (long int)opts->rtlsdr_center_freq;
  if (state != NULL && state->dmr_rest_channel > 0 && state->dmr_rest_channel < 0xFFFF &&
      state->trunk_chan_map[state->dmr_rest_channel] != 0)
    return state->trunk_chan_map[state->dmr_rest_channel];
  if (state != NULL && state->p25_cc_freq != 0)
    return state->p25_cc_freq;
  return 0;
}

const char * trunk_get_freq_label(const dsd_state * state, long int freq)
{
  if (state == NULL || freq <= 0)
    return NULL;
  for (int i = 0; i < state->lcn_freq_count && i < LCN_MAX; i++)
  {
    if (state->trunk_lcn_freq[i] > 0 && labs(state->trunk_lcn_freq[i] - freq) <= 500 &&
        g_trunk_lcn_label[i][0] != '\0')
      return g_trunk_lcn_label[i];
  }
  static char num_buf[16];
  for (int ch = 1; ch < 0xFFFF; ch++)
  {
    if (state->trunk_chan_map[ch] > 0 && labs(state->trunk_chan_map[ch] - freq) <= 500)
    {
      snprintf(num_buf, sizeof(num_buf), "%d", ch);
      return num_buf;
    }
  }
  return NULL;
}

const char * trunk_get_freq_desc(const dsd_state * state, long int freq)
{
  if (state == NULL || freq <= 0)
    return NULL;
  for (int i = 0; i < state->lcn_freq_count && i < LCN_MAX; i++)
  {
    if (state->trunk_lcn_freq[i] > 0 && labs(state->trunk_lcn_freq[i] - freq) <= 500 &&
        g_trunk_lcn_desc[i][0] != '\0')
      return g_trunk_lcn_desc[i];
  }
  return NULL;
}

void trunk_set_cc_freq_if_valid(dsd_opts * opts, dsd_state * state, long int freq)
{
  if (opts == NULL || state == NULL || freq <= 0)
    return;
  if (opts->p25_trunk == 1 && state->lcn_freq_count > 0 && !trunk_is_imported_freq(state, freq))
    return;
  if (opts->p25_trunk == 1 && state->p25_cc_freq != 0 && freq != state->p25_cc_freq)
  {
    if (g_trunk_manual_tune_bursts > 0)
    {
      if ((time(NULL) - g_trunk_manual_tune_time) < 2)
      {
        g_trunk_manual_tune_bursts--;
        return;
      }
      g_trunk_manual_tune_bursts = 0;
    }
  }
  g_trunk_cap_plus_cc_freq = 0;
  state->p25_cc_freq = freq;
}

int trunk_is_cap_plus_cc_freq(long int freq)
{
  return (freq > 0 && freq == g_trunk_cap_plus_cc_freq) ? 1 : 0;
}

void trunk_clear_cap_plus_cc_freq(void)
{
  g_trunk_cap_plus_cc_freq = 0;
}

int trunk_csv_is_cap_plus(const dsd_state * state)
{
  if (state == NULL)
    return 0;
  for (int ch = 1; ch <= 15; ch += 2)
  {
    if (state->trunk_chan_map[ch] != 0 &&
        state->trunk_chan_map[ch] == state->trunk_chan_map[ch + 1])
      return 1;
  }
  return 0;
}

int trunk_get_t3_cc_lpcn(dsd_state * state)
{
  if (state == NULL)
    return 0;
  if (strncmp(state->dmr_site_parms, "TIII", 4) != 0 && state->dmr_t3_syscode == 0)
    return 0;
  if (g_t3_cc_lpcn > 0)
    return g_t3_cc_lpcn;
  if (state->p25_cc_freq > 0)
  {
    int fallback = 0;
    for (int ch = 1; ch < 0xFFF; ch++)
    {
      if (state->trunk_chan_map[ch] == state->p25_cc_freq)
      {
        if (ch != 999)
          return ch;
        fallback = ch;
      }
    }
    return fallback;
  }
  return 0;
}

int trunk_get_t3_cur_lpcn(dsd_opts * opts, dsd_state * state)
{
  if (state == NULL)
    return 0;
  if (strncmp(state->dmr_site_parms, "TIII", 4) != 0 && state->dmr_t3_syscode == 0)
    return 0;
  if (state->p25_vc_freq[0] != 0 && g_t3_vc_lpcn > 0)
    return g_t3_vc_lpcn;
  long int cur_freq = (opts != NULL) ? trunk_get_current_freq(opts, state) : 0;
  if (cur_freq > 0)
  {
    int match = 0;
    for (int ch = 1; ch < 0xFFE; ch++)
    {
      if (state->trunk_chan_map[ch] == cur_freq)
      {
        if (ch != 999) { match = ch; break; }
        match = ch;
      }
    }
    if (match > 0)
      return match;
  }
  if (state->p25_vc_freq[0] == 0 && (opts == NULL || opts->p25_is_tuned == 0))
  {
    if (g_t3_cc_lpcn > 0)
      return g_t3_cc_lpcn;
    return trunk_get_t3_cc_lpcn(state);
  }
  if (g_t3_vc_lpcn > 0)
    return g_t3_vc_lpcn;
  return 0;
}

int trunk_is_dmr_slot_blocked(dsd_opts * opts, dsd_state * state, int slot)
{
  if (opts == NULL || state == NULL || opts->p25_trunk == 0)
    return 0;

  uint16_t so = (slot == 0) ? state->dmr_so : state->dmr_soR;
  uint8_t alg = (slot == 0) ? state->payload_algid : state->payload_algidR;
  uint32_t tg = (slot == 0) ? (uint32_t)state->lasttg : (uint32_t)state->lasttgR;

  if (state->tg_hold != 0 && tg != 0 && tg != state->tg_hold)
    return 1;

  int8_t gi = (slot == 0) ? state->gi[0] : state->gi[1];
  if (!(state->tg_hold != 0 && tg == state->tg_hold))
  {
    if (gi == 0 && opts->trunk_tune_group_calls == 0)
      return 1;
    if (gi == 1 && opts->trunk_tune_private_calls == 0)
      return 1;
  }

  char mode[8];
  sprintf(mode, "%s", "");
  if (gi != 1)
  {
    sprintf(mode, "%s", (opts->trunk_use_allow_list == 1) ? "B" : "");
    if (tg != 0)
    {
      for (unsigned int i = 0; i < state->group_tally; i++)
      {
        if (state->group_array[i].groupNumber == tg)
        {
          snprintf(mode, sizeof(mode), "%s", state->group_array[i].groupMode);
          break;
        }
      }
    }
  }
  if (tg != 0)
  {
    if (state->tg_hold != 0 && tg == state->tg_hold)
      sprintf(mode, "%s", "A");
    if (strcmp(mode, "B") == 0 || strcmp(mode, "DE") == 0)
      return 1;
  }

  if (opts->trunk_tune_enc_calls == 0 &&
      (((so & 0x40) != 0 && so != 0x100) || (alg != 0 && alg != 0x80)))
  {
    if (strcmp(mode, "A") != 0)
      return 1;
  }

  return 0;
}

void trunk_get_dmr_channel_str(dsd_opts * opts, dsd_state * state, long int cur_freq, char * buf, size_t buf_sz)
{
  if (buf == NULL || buf_sz == 0)
    return;
  buf[0] = '\0';
  if (state == NULL)
    return;
  int lls = state->lastsynctype;
  if (lls == 0 || lls == 1 || lls == 35 || lls == 36 ||
      (lls == -1 && opts != NULL && opts->frame_dmr == 0))
    return;

  int is_cap_plus = (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 || state->dmr_rest_channel > 0);
  int is_xpt = (strcmp(state->dmr_branding_sub, "XPT ") == 0);
  int is_con_plus = (strcmp(state->dmr_branding_sub, "Con+ ") == 0);
  int is_t3 = (strncmp(state->dmr_site_parms, "TIII", 4) == 0 || state->dmr_t3_syscode != 0);

  if (is_xpt)
  {
    if (cur_freq > 0)
    {
      for (int lcn = 1; lcn <= 8; lcn++)
      {
        if (state->trunk_chan_map[lcn] != 0 && labs(state->trunk_chan_map[lcn] - cur_freq) <= 500)
        {
          snprintf(buf, buf_sz, "LCN: %d", lcn);
          return;
        }
      }
    }
    else if (state->p25_vc_freq[0] == 0 && state->dmr_xpt_free_lcn >= 1 && state->dmr_xpt_free_lcn <= 8)
    {
      snprintf(buf, buf_sz, "LCN: %d", state->dmr_xpt_free_lcn);
    }
    return;
  }

  if (is_cap_plus)
  {
    if (cur_freq > 0)
    {
      for (int ch = 1; ch <= 32; ch++)
      {
        if (state->trunk_chan_map[ch] == cur_freq)
        {
          int lsn1 = ((ch - 1) & ~1) + 1;
          snprintf(buf, buf_sz, "LSN: %d/%d", lsn1, lsn1 + 1);
          return;
        }
      }
    }
    if (state->dmr_egps_time != 0 && (time(NULL) - state->dmr_egps_time) <= 5)
      return;
    int cur_lsn = g_cap_plus_cur_lsn;
    if (cur_lsn <= 0 && state->p25_vc_freq[0] == 0 && state->dmr_rest_channel > 0)
      cur_lsn = state->dmr_rest_channel;
    if (cur_lsn > 0)
    {
      int lsn1 = ((cur_lsn - 1) & ~1) + 1;
      snprintf(buf, buf_sz, "LSN: %d/%d", lsn1, lsn1 + 1);
    }
    return;
  }

  if (is_t3)
  {
    if (state->p25_vc_freq[0] != 0 && g_t3_vc_lpcn > 0)
    {
      snprintf(buf, buf_sz, "LPCN: %d", g_t3_vc_lpcn);
      return;
    }
    if (cur_freq > 0)
    {
      int match = 0;
      for (int ch = 1; ch < 0xFFF; ch++)
      {
        if (state->trunk_chan_map[ch] == cur_freq)
        {
          if (ch != 999) { match = ch; break; }
          match = ch;
        }
      }
      if (match > 0)
      {
        snprintf(buf, buf_sz, "LPCN: %d", match);
        return;
      }
    }
    if (state->p25_vc_freq[0] == 0 && g_t3_cc_lpcn > 0)
      snprintf(buf, buf_sz, "LPCN: %d", g_t3_cc_lpcn);
    else if (g_t3_vc_lpcn > 0)
      snprintf(buf, buf_sz, "LPCN: %d", g_t3_vc_lpcn);
    return;
  }

  if (is_con_plus)
  {
    if (cur_freq > 0)
    {
      for (int ch = 1; ch <= 32; ch++)
      {
        if (state->trunk_chan_map[ch] == cur_freq)
        {
          snprintf(buf, buf_sz, "LCN: %d", ch);
          return;
        }
      }
    }
    return;
  }

  if (cur_freq > 0)
  {
    for (int ch = 1; ch <= 31; ch += 2)
    {
      if (state->trunk_chan_map[ch] == cur_freq && state->trunk_chan_map[ch + 1] == cur_freq)
      {
        snprintf(buf, buf_sz, "LSN: %d/%d", ch, ch + 1);
        return;
      }
    }
    int match = 0;
    for (int ch = 1; ch < 0xFFF; ch++)
    {
      if (state->trunk_chan_map[ch] == cur_freq)
      {
        if (ch != 999) { match = ch; break; }
        match = ch;
      }
    }
    if (match > 0)
      snprintf(buf, buf_sz, "LPCN: %d", match);
  }
}

int csvChanImport(dsd_opts * opts, dsd_state * state) //channel map import
{
  trunk_ensure_access_arrays_inited();
  trunk_reset_dmr_channel_state();
  dmr_lcn_finder_reset();
  dmr_cc_scan_reset();
  scanner_clear_channel_stats();
  g_trunk_cap_plus_cc_freq = 0;
  memset(g_trunk_lcn_label, 0, sizeof(g_trunk_lcn_label));
  memset(g_trunk_lcn_desc, 0, sizeof(g_trunk_lcn_desc));
  if (state != NULL)
  {
    state->dmr_rest_channel = -1;
    state->p25_cc_freq = 0;
  }
  g_trunk_opts = opts;
  g_trunk_state = state;
  char filename[1024] = "filename.csv";
  sprintf (filename, "%s", opts->chan_in_file);

  char buffer[BSIZE];
  FILE * fp;
  fp = fopen(filename, "r");
  if (fp == NULL) {
    printf("Unable to open channel map file '%s'\n", filename);
    //have this return -1 and handle it inside of main
    exit(1);
  }
  int row_count = 0;
  int field_count = 0;

  long int chan_number = 0;

  while (fgets(buffer, BSIZE, fp)) {
    field_count = 0;
    row_count++;
    if (row_count == 1)
    {
      if ((unsigned char)buffer[0] == 0xEF &&
          (unsigned char)buffer[1] == 0xBB &&
          (unsigned char)buffer[2] == 0xBF)
        memmove(buffer, buffer + 3, strlen(buffer + 3) + 1);

      char line_copy[BSIZE];
      snprintf(line_copy, sizeof(line_copy), "%s", buffer);
      size_t hlen = strlen(line_copy);
      while (hlen > 0 && (line_copy[hlen - 1] == '\n' || line_copy[hlen - 1] == '\r'))
        line_copy[--hlen] = '\0';
      char * c1 = strchr(line_copy, ',');
      int is_header = 1;
      if (c1 != NULL)
      {
        char * p2 = c1 + 1;
        char * end_f = NULL;
        while (*p2 == ' ' || *p2 == '\t')
          p2++;
        long f_test = strtol(p2, &end_f, 10);
        if (end_f != p2 && f_test >= 1000000L)
          is_header = 0;
      }
      if (is_header)
      {
        if (hlen > 0)
        {
          dmr_lcn_finder_set_header(line_copy);
          dmr_cc_scan_set_header(line_copy);
        }
        continue; //don't want labels
      }
    }
    chan_number = -1;
    long int row_freq = 0;
    int lcn_idx = -1;
    int has_access_col = 0;
    int parsed_cc = -1;
    char col0_raw[32];
    col0_raw[0] = '\0';
    char col3_raw[64];
    col3_raw[0] = '\0';
    char * cursor = buffer;
    char * field = NULL;
    while (cursor != NULL) {
      field = cursor;
      char * comma = strchr(cursor, ',');
      if (comma != NULL)
      {
        *comma = '\0';
        cursor = comma + 1;
      }
      else
      {
        cursor = NULL;
      }

      if (field_count == 0)
      {
        char * p0 = field;
        while (*p0 == ' ' || *p0 == '\t')
          p0++;
        snprintf(col0_raw, sizeof(col0_raw), "%s", p0);
        size_t l0 = strlen(col0_raw);
        while (l0 > 0 && (col0_raw[l0 - 1] == '\n' || col0_raw[l0 - 1] == '\r' ||
                          col0_raw[l0 - 1] == ' ' || col0_raw[l0 - 1] == '\t'))
          col0_raw[--l0] = '\0';
        if (col0_raw[0] == '\0')
        {
          chan_number = 0;
        }
        else if (col0_raw[0] == '#' || (col0_raw[0] == '/' && col0_raw[1] == '/'))
        {
          chan_number = -1;
        }
        else
        {
          char * end0 = NULL;
          long val = strtol(col0_raw, &end0, 10);
          while (end0 && (*end0 == ' ' || *end0 == '\t' || *end0 == '\r' || *end0 == '\n'))
            end0++;
          if (end0 != col0_raw && *end0 == '\0' && val >= 0 && val < 0xFFFF)
            chan_number = val;
          else
            chan_number = 0;
        }
      }

      if (field_count == 1 && chan_number >= 0)
      {
        sscanf (field, "%ld", &row_freq);
        if (row_freq > 0)
        {
          if (chan_number > 0)
          {
            state->trunk_chan_map[chan_number] = row_freq;
            //adding this should be compatible with EDACS, test and obsolete the LCN Import function if desired
            if (state->lcn_freq_count < LCN_MAX)
            {
              state->trunk_lcn_freq[state->lcn_freq_count] = row_freq;
              lcn_idx = state->lcn_freq_count;
              state->lcn_freq_count++; //keep tally of number of Frequencies imported
            }
          }
          else
          {
            int dup = 0;
            for (int k = 0; k < state->lcn_freq_count && k < LCN_MAX; k++)
            {
              if (state->trunk_lcn_freq[k] == row_freq)
              {
                lcn_idx = k;
                dup = 1;
                break;
              }
            }
            if (!dup && state->lcn_freq_count < LCN_MAX)
            {
              state->trunk_lcn_freq[state->lcn_freq_count] = row_freq;
              lcn_idx = state->lcn_freq_count;
              state->lcn_freq_count++;
            }
          }
          if (lcn_idx >= 0 && lcn_idx < LCN_MAX && col0_raw[0] != '\0' &&
              !(chan_number == 0 && strcmp(col0_raw, "0") == 0))
            snprintf(g_trunk_lcn_label[lcn_idx], sizeof(g_trunk_lcn_label[lcn_idx]), "%s", col0_raw);
        }
      }

      if (field_count == 2 && chan_number >= 0 && row_freq > 0)
      {
        char * p = field;
        while (*p == ' ' || *p == '\t')
          p++;
        if (*p != '\0' && *p != '\r' && *p != '\n')
        {
          snprintf(col3_raw, sizeof(col3_raw), "%s", p);
          size_t clen = strlen(col3_raw);
          while (clen > 0 && (col3_raw[clen - 1] == '\n' || col3_raw[clen - 1] == '\r' || col3_raw[clen - 1] == ' ' || col3_raw[clen - 1] == '\t'))
            col3_raw[--clen] = '\0';

          char * end_dec = NULL;
          long cc_val = strtol(p, &end_dec, 10);
          while (end_dec && (*end_dec == ' ' || *end_dec == '\t' || *end_dec == '\r' || *end_dec == '\n'))
            end_dec++;
          int valid_dec = (end_dec != p && end_dec != NULL && *end_dec == '\0');

          if (valid_dec)
          {
            if (cc_val >= 0 && cc_val <= 63)
            {
              parsed_cc = (int)cc_val;
              if (chan_number > 0)
                g_trunk_chan_cc[chan_number] = (int)cc_val;
              if (lcn_idx >= 0 && lcn_idx < LCN_MAX)
                g_trunk_lcn_cc[lcn_idx] = (int)cc_val;
              g_trunk_has_access_codes = 1;
              has_access_col = 1;
            }
            else if (cc_val == -1)
            {
              if (chan_number > 0)
              {
                g_trunk_chan_cc[chan_number] = -1;
                g_trunk_chan_nac[chan_number] = -1;
              }
              if (lcn_idx >= 0 && lcn_idx < LCN_MAX)
              {
                g_trunk_lcn_cc[lcn_idx] = -1;
                g_trunk_lcn_nac[lcn_idx] = -1;
              }
              g_trunk_has_access_codes = 1;
              has_access_col = 1;
            }
          }

          char * end_hex = NULL;
          long nac_val = strtol(p, &end_hex, 16);
          while (end_hex && (*end_hex == ' ' || *end_hex == '\t' || *end_hex == '\r' || *end_hex == '\n'))
            end_hex++;
          int valid_hex = (end_hex != p && end_hex != NULL && *end_hex == '\0');

          if (!(valid_dec && cc_val == -1) && valid_hex && nac_val >= 0 && nac_val <= 0xFFF)
          {
            if (chan_number > 0)
              g_trunk_chan_nac[chan_number] = (int)nac_val;
            if (lcn_idx >= 0 && lcn_idx < LCN_MAX)
              g_trunk_lcn_nac[lcn_idx] = (int)nac_val;
            g_trunk_has_access_codes = 1;
            has_access_col = 1;
          }
        }
      }

      field_count++;
    }
    if (chan_number >= 0 && row_freq > 0)
    {
      if (!has_access_col && col3_raw[0] != '\0' && lcn_idx >= 0 && lcn_idx < LCN_MAX)
        snprintf(g_trunk_lcn_desc[lcn_idx], sizeof(g_trunk_lcn_desc[lcn_idx]), "%s", col3_raw);
      dmr_lcn_finder_register_csv_row(chan_number, row_freq, parsed_cc, col3_raw);
      dmr_cc_scan_register_csv_row(chan_number, row_freq, col3_raw);
      if (chan_number == 0 && col0_raw[0] != '\0' && strcmp(col0_raw, "0") != 0)
        fprintf (stderr, "Channel [%s] [%09ld]", col0_raw, row_freq);
      else
        fprintf (stderr, "Channel [%05ld] [%09ld]", chan_number, row_freq);
      if (has_access_col)
      {
        int disp_cc = (chan_number > 0) ? g_trunk_chan_cc[chan_number] : ((lcn_idx >= 0 && lcn_idx < LCN_MAX) ? g_trunk_lcn_cc[lcn_idx] : -1);
        int disp_nac = (chan_number > 0) ? g_trunk_chan_nac[chan_number] : ((lcn_idx >= 0 && lcn_idx < LCN_MAX) ? g_trunk_lcn_nac[lcn_idx] : -1);
        if (disp_cc >= 0)
          fprintf (stderr, " [CC/RAN: %02d | NAC: %03X]", disp_cc, disp_nac >= 0 ? disp_nac : 0);
        else if (disp_nac >= 0)
          fprintf (stderr, " [NAC: %03X]", disp_nac);
      }
      fprintf (stderr, "\n");
    }

  }

  fclose(fp);
  return 0;

}

//Decimal Variant of Key Import
int csvKeyImportDec(dsd_opts * opts, dsd_state * state) //multi-key support
{
  char filename[1024] = "filename.csv";
  sprintf (filename, "%s", opts->key_in_file);

  char buffer[BSIZE];
  FILE * fp;
  fp = fopen(filename, "r");
  if (fp == NULL) {
    printf("Unable to open file '%s'\n", filename);
    exit(1);
  }
  int row_count = 0;
  int field_count = 0;

  unsigned long long int keynumber = 0;
  unsigned long long int keyvalue = 0;

  uint16_t hash = 0;
  uint8_t hash_bits[24];
  memset (hash_bits, 0, sizeof(hash_bits));

  while (fgets(buffer, BSIZE, fp)) {
    field_count = 0;
    row_count++;
    if (row_count == 1)
      continue; //don't want labels
    char * cursor = buffer;
    char * field = NULL;
    while (cursor != NULL) {
      field = cursor;
      char * comma = strchr(cursor, ',');
      if (comma != NULL)
      {
        *comma = '\0';
        cursor = comma + 1;
      }
      else
      {
        cursor = NULL;
      }

      if (field_count == 0)
      {
        sscanf (field, "%lld", &keynumber);
        if (keynumber > 0xFFFF) //if larger than 16-bits, get its hash instead
        {
          keynumber = keynumber & 0xFFFFFF; //truncate to 24-bits (max allowed)
          for (int i = 0; i < 24; i++)
          {
            hash_bits[i] = ((keynumber << i) & 0x800000) >> 23; //load into array for CRC16
          }
          hash = ComputeCrcCCITT16d (hash_bits, 24);
          keynumber = hash & 0xFFFF; //make sure its no larger than 16-bits
          fprintf (stderr, "Hashed ");
        }

      }

      if (field_count == 1)
      {
        sscanf (field, "%lld", &keyvalue);
        state->rkey_array[keynumber] = keyvalue & 0xFFFFFFFFFF; //doesn't exceed 40-bit value
      }

      field_count++;
    }
    fprintf (stderr, "Key [%03lld] [%05lld]", keynumber, state->rkey_array[keynumber]);
    fprintf (stderr, "\n");
    hash = 0;

  }
  fclose(fp);
  return 0;
}

//Hex Variant of Key Import
int csvKeyImportHex(dsd_opts * opts, dsd_state * state) //key import for hex keys
{
  char filename[1024] = "filename.csv";
  sprintf (filename, "%s", opts->key_in_file);
  char buffer[BSIZE];
  FILE * fp;
  fp = fopen(filename, "r");
  if (fp == NULL) {
    printf("Unable to open file '%s'\n", filename);
    exit(1);
  }
  int row_count = 0;
  int field_count = 0;
  unsigned long long int keynumber;

  while (fgets(buffer, BSIZE, fp)) {
    field_count = 0;
    row_count++;
    if (row_count == 1)
      continue; //don't want labels
    char * cursor = buffer;
    char * field = NULL;
    while (cursor != NULL) {
      field = cursor;
      char * comma = strchr(cursor, ',');
      if (comma != NULL)
      {
        *comma = '\0';
        cursor = comma + 1;
      }
      else
      {
        cursor = NULL;
      }

      if (field_count == 0)
      {
        sscanf (field, "%llX", &keynumber);
      }

      if (field_count == 1)
      {
        sscanf (field, "%llX", &state->rkey_array[keynumber]);
      }

      //this could also theoretically nuke other keys that are at the same offset
      if (field_count == 2)
      {
        sscanf (field, "%llX", &state->rkey_array[keynumber+0x101]);
      }

      if (field_count == 3)
      {
        sscanf (field, "%llX", &state->rkey_array[keynumber+0x201]);
      }

      if (field_count == 4)
      {
        sscanf (field, "%llX", &state->rkey_array[keynumber+0x301]);
      }

      field_count++;
    }

    fprintf (stderr, "Key [%04llX] [%016llX]", keynumber, state->rkey_array[keynumber]);

    //if longer key is loaded (or clash with the 0x101, 0x201, 0x301 offset, then print the full key listing)
    if ( (state->rkey_array[keynumber+0x101] != 0) || (state->rkey_array[keynumber+0x201] != 0) || (state->rkey_array[keynumber+0x301] != 0) )
      fprintf (stderr, " [%016llX] [%016llX] [%016llX]", state->rkey_array[keynumber+0x101], state->rkey_array[keynumber+0x201], state->rkey_array[keynumber+0x301]);
    fprintf (stderr, "\n");

  }
  fclose(fp);
  return 0;
}

//import csv file with p25 bandplan information
int csv_bandplan_import(dsd_opts * opts, dsd_state * state)
{
  char filename[1024] = "filename.csv";
  sprintf (filename, "%s", opts->bandplan_file);
  char buffer[BSIZE];
  FILE * fp;
  fp = fopen(filename, "r");
  if (fp == NULL) {
    printf("Unable to open file '%s'\n", filename);
    exit(1);
  }
  
  int row_count = 0;
  int field_count = 0;

  long int base_freq = 0; //base frequency in Hertz (851375000)
  int spacing = 0; //usually 50 or 100
  int iden = 0;   //0-F in decimal (0-15)
  int type = -1; //(FDMA, TDMA, or 4SLOT)

  while (fgets(buffer, BSIZE, fp))
  {
    field_count = 0;
    row_count++;
    if (row_count == 1)
      continue; //don't want labels
    char * field = strtok(buffer, ","); //seperate by comma
    while (field)
    {

      if (field_count == 0)
        sscanf (field, "%d", &iden);

      if (field_count == 1)
        sscanf (field, "%ld", &base_freq);

      if (field_count == 2)
        sscanf (field, "%d", &spacing);

      if (field_count == 3)
      {

        if (strncmp(field, "FDMA", 4) == 0)
          type = 0;
        else if (strncmp(field, "TDMA", 4) == 0)
          type = 3;
        else if (strncmp(field, "4SLOT", 5) == 0)
          type = 4;

      }

      field = strtok(NULL, ",");
      field_count++;
    }

    //Skip setting if iden value out of range
    if (iden > 15)
      goto RESET;

    //Skip setting if invalid values or not set
    else if (type == -1)
      goto RESET;

    else if (base_freq <= 0)
      goto RESET;

    else if (spacing <= 0)
      goto RESET;

    state->p25_base_freq[iden] = base_freq / 5;   //internal and how it comes on IDEN message
    state->p25_chan_spac[iden] = spacing   / 125; //internal and how it comes on IDEN message
    state->p25_chan_type[iden] = type;
    state->p25_custom_bandplan = 1;

    if (type == 0)
    {
      fprintf (stderr, "IDEN: %d; Base: %ld; Spacing: %d; FDMA; \n", iden, base_freq, spacing);
      state->p25_chan_tdma[iden] = 0;
    }
    else if (type == 3)
    {
      fprintf (stderr, "IDEN: %d; Base: %ld; Spacing: %d; TDMA; \n", iden, base_freq, spacing);
      state->p25_chan_tdma[iden] = 1;
    }
    else if (type == 4) //I don't even know if this really happens on P25, just going by what I got
    {
      fprintf (stderr, "IDEN: %d; Base: %ld; Spacing: %d; 4SLOT; \n", iden, base_freq, spacing);
      state->p25_chan_tdma[iden] = 1; //not sure what to even set on this, but going with 6000 sps
    }

    RESET:

    //reset values
    base_freq = 0;
    spacing = 0;
    iden = 0;
    type = -1;

  }

  if (state->p25_custom_bandplan == 1)
    fprintf (stderr, "P25 Custom Bandplan Enabled; Identifier Update Messages Disabled;\n");

  fclose(fp);
  return 0;

}
