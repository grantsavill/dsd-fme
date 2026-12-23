/*-------------------------------------------------------------------------------
* dsd_events.c
* DSD-FME event history init, watchdog, push, and related functions
*
*
* LWVMOBILE
* 2025-05 DSD-FME Florida Man Edition
*-----------------------------------------------------------------------------*/

#include "dsd.h" 
#include "git_ver.h"
#include "synctype.h"

//init each event history struct passed into here
void init_event_history (Event_History_I * event_struct, uint8_t start, uint8_t stop)
{
  for (uint8_t i = start; i < stop; i++)
  {
    event_struct->Event_History_Items[i].write = 0;
    event_struct->Event_History_Items[i].color_pair = 4;
    event_struct->Event_History_Items[i].systype = -1;
    event_struct->Event_History_Items[i].subtype = -1;
    event_struct->Event_History_Items[i].sys_id1 = 0;
    event_struct->Event_History_Items[i].sys_id2 = 0;
    event_struct->Event_History_Items[i].sys_id3 = 0;
    event_struct->Event_History_Items[i].sys_id4 = 0;
    event_struct->Event_History_Items[i].sys_id5 = 0;
    event_struct->Event_History_Items[i].gi = 0;
    event_struct->Event_History_Items[i].enc = 0;
    event_struct->Event_History_Items[i].enc_alg = 0;
    event_struct->Event_History_Items[i].enc_key = 0;
    event_struct->Event_History_Items[i].mi = 0;
    event_struct->Event_History_Items[i].svc = 0;
    event_struct->Event_History_Items[i].source_id = 0;
    event_struct->Event_History_Items[i].target_id = 0;
    sprintf (event_struct->Event_History_Items[i].src_str, "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].tgt_str, "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].t_name,  "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].s_name,  "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].t_mode,  "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].s_mode,  "%s", "BUMBLEBEETUNA");
    event_struct->Event_History_Items[i].channel = 0;
    event_struct->Event_History_Items[i].event_time = 0;

    memset  (event_struct->Event_History_Items[i].pdu, 0, sizeof(event_struct->Event_History_Items[0].pdu));
    sprintf (event_struct->Event_History_Items[i].sysid_string, "%s", "");
    sprintf (event_struct->Event_History_Items[i].alias, "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].gps_s, "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].text_message, "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].event_string, "%s", "BUMBLEBEETUNA");
    sprintf (event_struct->Event_History_Items[i].internal_str, "%s", "BUMBLEBEETUNA");
  }
}

void push_event_history (Event_History_I * event_struct)
{

  //Fixed, had it going in the wrong direction first time
  for (uint8_t i = 254; i >= 1; i--)
  {
    event_struct->Event_History_Items[i].write = event_struct->Event_History_Items[i-1].write;
    event_struct->Event_History_Items[i].color_pair = event_struct->Event_History_Items[i-1].color_pair;
    event_struct->Event_History_Items[i].systype = event_struct->Event_History_Items[i-1].systype;
    event_struct->Event_History_Items[i].subtype = event_struct->Event_History_Items[i-1].subtype;
    event_struct->Event_History_Items[i].sys_id1 = event_struct->Event_History_Items[i-1].sys_id1;
    event_struct->Event_History_Items[i].sys_id2 = event_struct->Event_History_Items[i-1].sys_id2;
    event_struct->Event_History_Items[i].sys_id3 = event_struct->Event_History_Items[i-1].sys_id3;
    event_struct->Event_History_Items[i].sys_id4 = event_struct->Event_History_Items[i-1].sys_id4;
    event_struct->Event_History_Items[i].sys_id5 = event_struct->Event_History_Items[i-1].sys_id5;
    event_struct->Event_History_Items[i].gi = event_struct->Event_History_Items[i-1].gi;
    event_struct->Event_History_Items[i].enc = event_struct->Event_History_Items[i-1].enc;
    event_struct->Event_History_Items[i].enc_alg = event_struct->Event_History_Items[i-1].enc_alg;
    event_struct->Event_History_Items[i].enc_key = event_struct->Event_History_Items[i-1].enc_key;
    event_struct->Event_History_Items[i].mi = event_struct->Event_History_Items[i-1].mi;
    event_struct->Event_History_Items[i].svc = event_struct->Event_History_Items[i-1].svc;
    event_struct->Event_History_Items[i].source_id = event_struct->Event_History_Items[i-1].source_id;
    event_struct->Event_History_Items[i].target_id = event_struct->Event_History_Items[i-1].target_id;
    sprintf (event_struct->Event_History_Items[i].src_str, "%s", event_struct->Event_History_Items[i-1].src_str);
    sprintf (event_struct->Event_History_Items[i].tgt_str, "%s", event_struct->Event_History_Items[i-1].tgt_str);
    sprintf (event_struct->Event_History_Items[i].t_name, "%s", event_struct->Event_History_Items[i-1].t_name);
    sprintf (event_struct->Event_History_Items[i].s_name, "%s", event_struct->Event_History_Items[i-1].s_name);
    sprintf (event_struct->Event_History_Items[i].t_mode, "%s", event_struct->Event_History_Items[i-1].t_mode);
    sprintf (event_struct->Event_History_Items[i].s_mode, "%s", event_struct->Event_History_Items[i-1].s_mode);
    event_struct->Event_History_Items[i].channel = event_struct->Event_History_Items[i-1].channel;
    event_struct->Event_History_Items[i].event_time = event_struct->Event_History_Items[i-1].event_time;

    memcpy  (event_struct->Event_History_Items[i].pdu, event_struct->Event_History_Items[i-1].pdu, sizeof(event_struct->Event_History_Items[0].pdu));
    sprintf (event_struct->Event_History_Items[i].sysid_string, "%s", event_struct->Event_History_Items[i-1].sysid_string);
    sprintf (event_struct->Event_History_Items[i].alias, "%s", event_struct->Event_History_Items[i-1].alias);
    sprintf (event_struct->Event_History_Items[i].gps_s, "%s", event_struct->Event_History_Items[i-1].gps_s);
    sprintf (event_struct->Event_History_Items[i].text_message, "%s", event_struct->Event_History_Items[i-1].text_message);
    sprintf (event_struct->Event_History_Items[i].event_string, "%s", event_struct->Event_History_Items[i-1].event_string);
    sprintf (event_struct->Event_History_Items[i].internal_str, "%s", event_struct->Event_History_Items[i-1].internal_str);
  }
}

void write_event_to_log_file (dsd_opts * opts, dsd_state * state, uint8_t slot, uint8_t swrite, char * event_string) //pass completed event string here that is in the struct
{

  //open log file
  FILE * event_log_file;
  event_log_file = fopen(opts->event_out_file, "a");

  if (event_log_file != NULL)
  {
    fprintf (event_log_file, "%s ", event_string);
    if (swrite == 1)
      fprintf (event_log_file, "Slot %d; ", slot+1);
    fprintf (event_log_file,"\n");

    char text_string[2000]; sprintf (text_string, "%s", "BUMBLEBEETUNA");
    if (strncmp(text_string, state->event_history_s[slot].Event_History_Items[0].text_message, 13) != 0)
      fprintf (event_log_file, "%s \n", state->event_history_s[slot].Event_History_Items[0].text_message);
    if (strncmp(text_string, state->event_history_s[slot].Event_History_Items[0].alias, 13) != 0)
      fprintf (event_log_file, " Talker Alias: %s \n", state->event_history_s[slot].Event_History_Items[0].alias);
    if (strncmp(text_string, state->event_history_s[slot].Event_History_Items[0].gps_s, 13) != 0)
      fprintf (event_log_file, " GPS: %s \n", state->event_history_s[slot].Event_History_Items[0].gps_s);
    if (strncmp(text_string, state->event_history_s[slot].Event_History_Items[0].internal_str, 13) != 0)
      fprintf (event_log_file, " DSD-FME: %s \n", state->event_history_s[slot].Event_History_Items[0].internal_str);

    //flush and close log file
    fflush (event_log_file);
    fclose (event_log_file);
  }
}

static int dmr_is_live_synctype (int synctype)
{
  return (synctype == 10 || synctype == 11 || synctype == 12 || synctype == 13 ||
          synctype == 32 || synctype == 33 || synctype == 34);
}

static last_heard_entry_t g_lh[LAST_HEARD_MAX];
static int g_lh_count = 0;
static int g_lh_vis_rows = 9;
static int g_lh_sort = 0; // 0=Recent, 1=Hits, 2=TGT
static int g_lh_order[LAST_HEARD_MAX];
static int g_lh_order_dirty = 1;

static int lh_cmp_hits (const void * a, const void * b)
{
  int ia = *(const int *)a;
  int ib = *(const int *)b;
  const last_heard_entry_t * ea = &g_lh[ia];
  const last_heard_entry_t * eb = &g_lh[ib];
  if (eb->hits != ea->hits)
    return (eb->hits > ea->hits) ? 1 : -1;
  if (eb->last_seen != ea->last_seen)
    return (eb->last_seen > ea->last_seen) ? 1 : -1;
  return ia - ib;
}

static int lh_cmp_tgt (const void * a, const void * b)
{
  int ia = *(const int *)a;
  int ib = *(const int *)b;
  const last_heard_entry_t * ea = &g_lh[ia];
  const last_heard_entry_t * eb = &g_lh[ib];
  if (ea->is_string != eb->is_string)
    return (int)ea->is_string - (int)eb->is_string;
  if (ea->is_string)
  {
    int sc = strcmp(ea->tgt_str, eb->tgt_str);
    if (sc != 0) return sc;
  }
  else if (ea->target_id != eb->target_id)
  {
    return (ea->target_id < eb->target_id) ? -1 : 1;
  }
  if (ea->gi != eb->gi)
    return (int)ea->gi - (int)eb->gi;
  if (eb->last_seen != ea->last_seen)
    return (eb->last_seen > ea->last_seen) ? 1 : -1;
  return ia - ib;
}

static void last_heard_rebuild_order (void)
{
  for (int i = 0; i < g_lh_count; i++)
    g_lh_order[i] = i;
  if (g_lh_count > 1)
  {
    if (g_lh_sort == 1)
      qsort(g_lh_order, (size_t)g_lh_count, sizeof(g_lh_order[0]), lh_cmp_hits);
    else if (g_lh_sort == 2)
      qsort(g_lh_order, (size_t)g_lh_count, sizeof(g_lh_order[0]), lh_cmp_tgt);
  }
  g_lh_order_dirty = 0;
}

int last_heard_get_sort (void)
{
  return g_lh_sort;
}

void last_heard_cycle_sort (void)
{
  g_lh_sort = (g_lh_sort + 1) % 3;
  g_lh_order_dirty = 1;
}

int last_heard_visible_rows (void)
{
  return (g_lh_vis_rows > 0) ? g_lh_vis_rows : 9;
}

void last_heard_set_visible_rows (int rows)
{
  g_lh_vis_rows = (rows > 0) ? rows : 1;
}

static void last_heard_record_event (const dsd_opts * opts, const dsd_state * state,
                                     const Event_History * ev, uint8_t slot)
{
  UNUSED(opts);
  if (ev == NULL || ev->subtype == 6)
    return;

  uint8_t is_str = (strncmp("BUMBLEBEETUNA", ev->src_str, 13) != 0) ? 1 : 0;
  const char * eff_tgt_str = (ev->tgt_str[0] != '\0' && strncmp("BUMBLEBEETUNA", ev->tgt_str, 13) != 0)
                                 ? ev->tgt_str
                                 : "-";
  if (!is_str && ev->target_id == 0 && (ev->source_id == 0 || ev->source_id == DMR_CC_GRANT_SRC))
    return;

  int8_t norm_gi = (ev->gi == 1) ? 1 : 0;
  int found = -1;
  for (int i = 0; i < g_lh_count; i++)
  {
    if (is_str)
    {
      if (g_lh[i].is_string == 1 && g_lh[i].gi == norm_gi &&
          strcmp(g_lh[i].tgt_str, eff_tgt_str) == 0)
      {
        found = i;
        break;
      }
    }
    else
    {
      if (g_lh[i].is_string == 0 && g_lh[i].gi == norm_gi &&
          g_lh[i].target_id == ev->target_id)
      {
        found = i;
        break;
      }
    }
  }

  last_heard_entry_t entry;
  time_t ev_time = (ev->event_time != 0) ? ev->event_time : time(NULL);
  if (found >= 0)
  {
    entry = g_lh[found];
    if (ev->source_id != DMR_CC_GRANT_SRC || (ev_time - entry.last_seen) >= 5)
      entry.hits++;
    if (found > 0)
      memmove(&g_lh[1], &g_lh[0], (size_t)found * sizeof(g_lh[0]));
  }
  else
  {
    memset(&entry, 0, sizeof(entry));
    entry.hits = 1;
    entry.target_id = ev->target_id;
    entry.gi = norm_gi;
    entry.is_string = is_str;
    if (is_str)
      snprintf(entry.tgt_str, sizeof(entry.tgt_str), "%s", eff_tgt_str);
    if (g_lh_count < LAST_HEARD_MAX)
      g_lh_count++;
    if (g_lh_count > 1)
      memmove(&g_lh[1], &g_lh[0], (size_t)(g_lh_count - 1) * sizeof(g_lh[0]));
  }

  entry.systype = ev->systype;
  entry.last_slot = slot;
  entry.last_seen = ev_time;
  entry.is_cap_xpt = (state != NULL &&
                      (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 ||
                       strcmp(state->dmr_branding_sub, "XPT ") == 0 ||
                       state->dmr_rest_channel > 0))
                         ? 1
                         : 0;
  if (is_str)
    snprintf(entry.src_str, sizeof(entry.src_str), "%s", ev->src_str);
  else if (ev->source_id != 0 && ev->source_id != DMR_CC_GRANT_SRC)
    entry.last_src = ev->source_id;

  if (strncmp("BUMBLEBEETUNA", ev->t_name, 13) != 0 && ev->t_name[0] != '\0')
    snprintf(entry.alias, sizeof(entry.alias), "%s", ev->t_name);

  g_lh[0] = entry;
  g_lh_order_dirty = 1;
}

void last_heard_record_call (const dsd_state * state, int systype, uint8_t slot,
                             uint32_t target_id, uint32_t source_id, int8_t gi,
                             time_t ev_time, int is_update)
{
  if (target_id == 0 || target_id == 0xFFFFFFU)
    return;

  int8_t norm_gi = (gi == 1) ? 1 : 0;
  time_t t = (ev_time != 0) ? ev_time : time(NULL);

  int found = -1;
  for (int i = 0; i < g_lh_count; i++)
  {
    if (g_lh[i].is_string == 0 && g_lh[i].gi == norm_gi &&
        g_lh[i].target_id == target_id)
    {
      found = i;
      break;
    }
  }
  if (found < 0 && is_update)
  {
    for (int i = 0; i < g_lh_count; i++)
    {
      if (g_lh[i].is_string == 0 && g_lh[i].target_id == target_id &&
          g_lh[i].last_seen == t)
      {
        found = i;
        break;
      }
    }
  }

  int keep_pos = (found > 0 && is_update && t < g_lh[0].last_seen);
  last_heard_entry_t entry;
  if (found >= 0)
  {
    entry = g_lh[found];
    if (!is_update)
      entry.hits++;
    if (entry.gi != norm_gi)
      entry.alias[0] = '\0';
    entry.gi = norm_gi;
    if (found > 0 && !keep_pos)
      memmove(&g_lh[1], &g_lh[0], (size_t)found * sizeof(g_lh[0]));
  }
  else
  {
    memset(&entry, 0, sizeof(entry));
    entry.hits = 1;
    entry.target_id = target_id;
    entry.gi = norm_gi;
    entry.is_string = 0;
    if (g_lh_count < LAST_HEARD_MAX)
      g_lh_count++;
    if (g_lh_count > 1)
      memmove(&g_lh[1], &g_lh[0], (size_t)(g_lh_count - 1) * sizeof(g_lh[0]));
  }

  entry.systype = systype;
  entry.last_slot = slot;
  entry.last_seen = (t > entry.last_seen) ? t : entry.last_seen;
  entry.is_cap_xpt = 0;
  if (source_id != 0 && source_id != 0xFFFFFFU && source_id != DMR_CC_GRANT_SRC)
    entry.last_src = source_id;

  if (entry.alias[0] == '\0' && state != NULL)
  {
    for (int k = 0; k < (int)state->group_tally; k++)
    {
      if (state->group_array[k].groupNumber == target_id &&
          (norm_gi != 1 || strcmp(state->group_array[k].groupMode, "D") == 0))
      {
        snprintf(entry.alias, sizeof(entry.alias), "%s", state->group_array[k].groupName);
        break;
      }
    }
  }

  g_lh[keep_pos ? found : 0] = entry;
  g_lh_order_dirty = 1;
}

int last_heard_count (void)
{
  return g_lh_count;
}

const last_heard_entry_t * last_heard_get (int idx)
{
  if (idx < 0 || idx >= g_lh_count)
    return NULL;
  if (g_lh_sort == 0)
    return &g_lh[idx];
  if (g_lh_order_dirty)
    last_heard_rebuild_order();
  return &g_lh[g_lh_order[idx]];
}

static int dmr_slot_has_call_burst (const dsd_state * state, uint8_t slot)
{
  uint8_t burst = (slot == 0) ? state->dmrburstL : state->dmrburstR;
  return (burst == 0 || burst == 1 || burst == 2 || burst == 16 || state->dmr_hangtime[slot]);
}

static void dmr_format_channel_label (const dsd_state * state, uint32_t chan, char * out, size_t out_sz)
{
  if (out == NULL || out_sz == 0)
    return;
  if (chan == 0 || state == NULL)
  {
    out[0] = '\0';
    return;
  }
  if (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 ||
      strcmp(state->dmr_branding_sub, "XPT ") == 0 ||
      state->dmr_rest_channel > 0)
    snprintf(out, out_sz, "LSN: %u", chan);
  else if (strncmp(state->dmr_site_parms, "TIII", 4) == 0 || state->dmr_t3_syscode != 0)
    snprintf(out, out_sz, "LPCN: %u", chan);
  else
    snprintf(out, out_sz, "LCN: %u", chan);
}

static uint32_t dmr_resolve_event_channel (dsd_opts * opts, dsd_state * state, uint8_t slot, char * out, size_t out_sz)
{
  if (out != NULL && out_sz > 0)
    out[0] = '\0';
  if (opts == NULL || state == NULL)
    return 0;

  char raw[32] = "";
  long int cur_f = trunk_get_current_freq(opts, state);
  trunk_get_dmr_channel_str(opts, state, cur_f, raw, sizeof(raw));
  int c1 = 0, c2 = 0;
  if (sscanf(raw, "LPCN: %d", &c1) == 1 && c1 > 0)
  {
    if (out != NULL && out_sz > 0)
      snprintf(out, out_sz, "LPCN: %u", (uint32_t)c1);
    return (uint32_t)c1;
  }
  if (sscanf(raw, "LSN: %d/%d", &c1, &c2) == 2 && c1 > 0)
  {
    uint32_t lsn = (uint32_t)(c1 + (slot & 1));
    if (out != NULL && out_sz > 0)
      snprintf(out, out_sz, "LSN: %u", lsn);
    return lsn;
  }
  if (sscanf(raw, "LCN: %d", &c1) == 1 && c1 > 0)
  {
    if (out != NULL && out_sz > 0)
      snprintf(out, out_sz, "LCN: %u", (uint32_t)c1);
    return (uint32_t)c1;
  }
  return 0;
}

static void flush_current_event_history (dsd_opts * opts, dsd_state * state, uint8_t slot, uint8_t swrite, uint32_t next_source_id)
{
  Event_History_I * event_struct = &state->event_history_s[slot];
  uint32_t last_source_id = event_struct->Event_History_Items[0].source_id;
  if (last_source_id == 0)
    return;

  if (opts->event_out_file[0] != 0)
    write_event_to_log_file(opts, state, slot, swrite, event_struct->Event_History_Items[0].event_string);

  event_struct->Event_History_Items[0].write = 1; //written, or pushed at this point

  if (opts->static_wav_file == 0 && opts->dmr_stereo_wav == 1 &&
      last_source_id != DMR_CC_GRANT_SRC &&
      event_struct->Event_History_Items[0].subtype != 6)
  {
    if (slot == 0)
    {
      if (opts->wav_out_f != NULL)
        opts->wav_out_f = close_and_rename_wav_file(opts->wav_out_f, opts->wav_out_file, opts->wav_out_dir, opts->wav_custom_tag, event_struct);
      opts->wav_out_f = open_wav_file(opts->wav_out_dir, opts->wav_out_file, 8000, 0);
    }
    else if (slot == 1)
    {
      if (opts->wav_out_fR != NULL)
        opts->wav_out_fR = close_and_rename_wav_file(opts->wav_out_fR, opts->wav_out_fileR, opts->wav_out_dir, opts->wav_custom_tag, event_struct);
      opts->wav_out_fR = open_wav_file(opts->wav_out_dir, opts->wav_out_fileR, 8000, 0);
    }
  }

  last_heard_record_event (opts, state, &event_struct->Event_History_Items[0], slot);
  push_event_history (event_struct);
  init_event_history (event_struct, 0, 1);

  //clear out some strings and things
  memset(state->ysf_txt, 0, sizeof(state->ysf_txt));
  memset(state->dstar_gps, 0, sizeof(state->dstar_gps));
  memset(state->dstar_txt, 0, sizeof(state->dstar_txt));
  if (next_source_id == 0)
    state->gi[slot] = -1; //return to an unset value only when call has cleared

  //end of voice call alert
  if (opts->call_alert == 1 && last_source_id != DMR_CC_GRANT_SRC)
    beeper (opts, state, slot, 40, 86, 3);
}

// run once per loop to check for and push and update event history
void watchdog_event_history (dsd_opts * opts, dsd_state * state, uint8_t slot)
{
  if (dmr_lcn_finder_is_audio_muted(opts))
    return;

  //create a pointer to the current slot event history
  Event_History_I * event_struct = &state->event_history_s[slot];

  //is this a TDMA slot (append Slot value to end of written event history)
  uint8_t swrite = 0;

  //who is currently talking
  uint32_t source_id = 0;
  uint32_t target_id = 0;

  //last values pulled from the event history
  uint32_t last_source_id = event_struct->Event_History_Items[0].source_id;
  uint32_t last_target_id = event_struct->Event_History_Items[0].target_id;

  if (slot == 0)
  {
    source_id = state->lastsrc;
    target_id = state->lasttg;
  }
  else
  {
    source_id = state->lastsrcR;
    target_id = state->lasttgR;
  }

  if (opts->playfiles == 0 && dmr_is_live_synctype(state->lastsynctype) &&
      (last_source_id == 0 || event_struct->Event_History_Items[0].subtype == 6) &&
      !dmr_slot_has_call_burst(state, slot))
    source_id = 0;

  //if DMR BS or P25P2, then flag the swrite, so write can append slot value to event history log //|| state->lastsynctype == 32 || state->lastsynctype == 33 || state->lastsynctype == 34　MS
  if (state->lastsynctype == 10 || state->lastsynctype == 11 || state->lastsynctype == 12 || state->lastsynctype == 13)
    swrite = 1;
  
  else if (state->lastsynctype == 35 || state->lastsynctype == 36)
    swrite = 1;

  if (slot == 0) //BUGFIX: generic catch on FDMA systems so that we don't write duplicate data to slot 2 event history
  {
    //NXDN RID (TODO: Changeover to lastsrc later on)
    if (state->lastsynctype == 28 || state->lastsynctype == 29)
    {
      source_id = state->nxdn_last_rid;
      target_id = state->nxdn_last_tg;
    }

    if (state->lastsynctype == 30 || state->lastsynctype == 31) //YSF Fusion
    {
      target_id = 0;
      source_id = 0;
      if (strncmp(state->ysf_src, "          ", 10) != 0) //if this field does not have ten spaces in it
      {
        for (uint8_t i = 0; i < 11; i++)
          source_id += state->ysf_src[i]; //convert to sum value to make a distinct enough src value
      }
    }

    if (state->lastsynctype == 8 || state->lastsynctype == 9 || state->lastsynctype == 16 || state->lastsynctype == 17) //M17 STR
    {
      target_id = 0;
      source_id = (uint32_t)state->m17_src;
    }

    if (state->lastsynctype == 6 || state->lastsynctype == 7 || state->lastsynctype == 18 || state->lastsynctype == 19) //DSTAR
    {
      target_id = 0;
      source_id = 0;
      for (uint8_t i = 0; i < 12; i++)
        source_id += state->dstar_src[i]; //convert to sum value to make a distinct enough src value

      //need a strncmp here for 8 spaces in this field first so we don't blip a blank into the event history
      if (strncmp(state->dstar_src, "        ", 8) == 0)
        source_id = 0;
    }

    if (state->lastsynctype == 20 || state->lastsynctype == 24 || state->lastsynctype == 21 || state->lastsynctype == 25 || state->lastsynctype == 22 || state->lastsynctype == 26 || state->lastsynctype == 23 || state->lastsynctype == 27) //dPMR
    {
      target_id = 0;
      source_id = 0;
      for (uint8_t i = 0; i < 20; i++)
        source_id += state->dpmr_caller_id[i]; //convert to sum value to make a distinct enough src value

      //need a strncmp here for 8 spaces in this field first so we don't blip a blank into the event history
      if (strncmp(state->dpmr_caller_id, "      ", 6) == 0)
        source_id = 0;
    }

    if (state->lastsynctype == 14 || state->lastsynctype == 15 || state->lastsynctype == 37 || state->lastsynctype == 38) //EDACS Calls
    {
      target_id = 0;
      source_id = 0;
      if (opts->p25_is_tuned == 1)
        source_id = state->lastsrc;
      else if (opts->playfiles == 1)
        source_id = state->lastsrc;
    }

  }

  //call alert beep when new call detected
  if (last_source_id == 0 && source_id != 0 && source_id != DMR_CC_GRANT_SRC && opts->call_alert == 1)
    beeper (opts, state, slot, 40, 86, 3);

  int tg_changed = (last_source_id != 0 && source_id == last_source_id &&
                    last_source_id != DMR_CC_GRANT_SRC &&
                    event_struct->Event_History_Items[0].subtype != 6 &&
                    last_target_id != 0 && target_id != 0 && target_id != last_target_id);
  
  if ((source_id != last_source_id || tg_changed) && last_source_id != 0)
  {
    flush_current_event_history(opts, state, slot, swrite, source_id);
  }
  else if (source_id == 0 && last_source_id == 0 &&
           opts->static_wav_file == 0 && opts->dmr_stereo_wav == 1 &&
           ((dmr_is_live_synctype(state->lastsynctype) && !dmr_slot_has_call_burst(state, slot)) ||
            (state->lastsynctype == -1 && opts->frame_tetra == 0 && opts->frame_provoice == 0)))
  {
    if (slot == 0 && opts->wav_out_f != NULL && sf_seek(opts->wav_out_f, 0, SEEK_CUR) > 0)
    {
      opts->wav_out_f = close_and_delete_wav_file(opts->wav_out_f, opts->wav_out_file);
      opts->wav_out_f = open_wav_file(opts->wav_out_dir, opts->wav_out_file, 8000, 0);
    }
    else if (slot == 1 && opts->wav_out_fR != NULL && sf_seek(opts->wav_out_fR, 0, SEEK_CUR) > 0)
    {
      opts->wav_out_fR = close_and_delete_wav_file(opts->wav_out_fR, opts->wav_out_fileR);
      opts->wav_out_fR = open_wav_file(opts->wav_out_dir, opts->wav_out_fileR, 8000, 0);
    }
  }

}

//similar to above, but constantly testing and checking the most recent event only
//this will hopefully be more useful when dealing with an ongoing event with 
//features that update over time with embedded signalling, etc
void watchdog_event_current (dsd_opts * opts, dsd_state * state, uint8_t slot)
{
  if (dmr_lcn_finder_is_audio_muted(opts))
    return;

  //create a pointer to the current slot event history
  Event_History_I * event_struct = &state->event_history_s[slot];

  //ncurses color pairs
  uint8_t color_pair = 4; //default voice color (unknown gi)
  if (state->gi[slot] == 1)
    color_pair = 4; //default private voice color
  else if (state->gi[slot] == 0)
    color_pair = 4; //default group voice color

  //TODO: Flesh out more later on.
  uint32_t source_id = 0;
  uint32_t target_id = 0;
  char src_str[200]; memset (src_str, 0, sizeof(src_str));
  sprintf (src_str, "%s", "BUMBLEBEETUNA");
  char tgt_str[200]; memset (tgt_str, 0, sizeof(tgt_str));
  sprintf (tgt_str, "%s", "BUMBLEBEETUNA");

  //group import items
  char t_name[200]; memset (t_name, 0, sizeof(t_name));
  sprintf (t_name, "%s", "BUMBLEBEETUNA");
  char s_name[200]; memset (s_name, 0, sizeof(s_name));
  sprintf (s_name, "%s", "BUMBLEBEETUNA");
  char t_mode[200]; memset (t_mode, 0, sizeof(t_mode));
  sprintf (t_mode, "%s", "BUMBLEBEETUNA");
  char s_mode[200]; memset (s_mode, 0, sizeof(s_mode));
  sprintf (s_mode, "%s", "BUMBLEBEETUNA");

  uint16_t svc_opts = 0;
  uint8_t  subtype = 0;
  uint8_t  mfid = 0;
  uint32_t sys_id1 = 0;
  uint32_t sys_id2 = 0;
  uint32_t sys_id3 = 0;
  uint32_t sys_id4 = 0;
  uint32_t sys_id5 = 0;

  uint32_t channel = 0;
  char dmr_chan_str[32];
  dmr_chan_str[0] = '\0';

  uint8_t  enc    = 0;
  uint8_t  alg_id = 0;
  uint16_t key_id = 0;
  unsigned long long int mi;

  char sysid_string[200]; memset(sysid_string, 0, sizeof(sysid_string));
  sprintf (sysid_string, "%s", "");

  if (slot == 0)
  {
    source_id = state->lastsrc;
    target_id = state->lasttg;
    
    subtype = state->dmrburstL;
    mfid = state->dmr_fid;
    
    svc_opts = state->dmr_so;
    enc = (svc_opts >> 6) & 1;
    alg_id = state->payload_algid;
    key_id = (uint16_t)state->payload_keyid;

    mi = state->payload_mi;
  }
  else
  {
    source_id = state->lastsrcR;
    target_id = state->lasttgR;

    subtype = state->dmrburstR;
    mfid = state->dmr_fidR;

    svc_opts = state->dmr_soR;
    enc = (svc_opts >> 6) & 1;

    alg_id = state->payload_algidR;
    key_id = (uint16_t)state->payload_keyidR;
    mi = state->payload_miR;
  }

  if (opts->playfiles == 0 && dmr_is_live_synctype(state->lastsynctype) &&
      (event_struct->Event_History_Items[0].source_id == 0 || event_struct->Event_History_Items[0].subtype == 6) &&
      !dmr_slot_has_call_burst(state, slot))
    source_id = 0;

  //if P25 (if not P25, then these will all be zero anyways)
  sys_id1 = state->p2_wacn;
  sys_id2 = state->p2_sysid;
  if (state->nac != 0)
    sys_id3 = state->nac; //same as state->p2_cc, but zeroes out when no signal or error
  else sys_id3 = state->p2_cc;
  sys_id4 = state->p2_rfssid;
  sys_id5 = state->p2_siteid;

  if (sys_id1)
    sprintf (sysid_string, "P25_%05X%03X%03X_%d_%d", sys_id1, sys_id2, sys_id3, sys_id4, sys_id5);
  else sprintf (sysid_string, "P25_%03X", sys_id3);

  if (dmr_is_live_synctype(state->lastsynctype))
  {
    if (source_id == DMR_CC_GRANT_SRC)
    {
      channel = event_struct->Event_History_Items[0].channel;
      if (channel > 0)
        snprintf(dmr_chan_str, sizeof(dmr_chan_str), "LPCN: %u", channel);
    }
    else if (source_id != 0)
    {
      if (event_struct->Event_History_Items[0].source_id == source_id &&
          event_struct->Event_History_Items[0].target_id == target_id &&
          event_struct->Event_History_Items[0].systype == state->lastsynctype &&
          event_struct->Event_History_Items[0].subtype != 6 &&
          event_struct->Event_History_Items[0].channel != 0)
      {
        channel = event_struct->Event_History_Items[0].channel;
        dmr_format_channel_label(state, channel, dmr_chan_str, sizeof(dmr_chan_str));
      }
      else
      {
        channel = dmr_resolve_event_channel(opts, state, slot, dmr_chan_str, sizeof(dmr_chan_str));
      }
    }

    sys_id1 = state->dmr_t3_syscode;
    if (state->dmr_color_code <= 15)
      sys_id2 = state->dmr_color_code;
    else if (source_id != 0 &&
             event_struct->Event_History_Items[0].source_id == source_id &&
             event_struct->Event_History_Items[0].systype == state->lastsynctype &&
             event_struct->Event_History_Items[0].subtype != 6 &&
             event_struct->Event_History_Items[0].sys_id2 <= 15)
      sys_id2 = event_struct->Event_History_Items[0].sys_id2;
    else
      sys_id2 = 16;

    if (sys_id2 <= 15)
    {
      if (sys_id1)
        sprintf (sysid_string, "DMR_%X_CC_%d", sys_id1, sys_id2);
      else sprintf (sysid_string, "DMR_CC_%d", sys_id2);
    }
    else
    {
      if (sys_id1)
        sprintf (sysid_string, "DMR_%X", sys_id1);
      else sprintf (sysid_string, "DMR");
    }
  }

  if (slot == 0) //BUGFIX: generic catch on FDMA systems so that we don't write duplicate data to slot 2 event history
  {
    //NXDN RID (TODO: Changeover to lastsrc and lasttg later on)
    if (state->lastsynctype == 28 || state->lastsynctype == 29)
    {
      source_id = state->nxdn_last_rid;
      target_id = state->nxdn_last_tg;
      if (source_id != 0 &&
          event_struct->Event_History_Items[0].source_id == source_id &&
          event_struct->Event_History_Items[0].target_id == target_id &&
          event_struct->Event_History_Items[0].systype == state->lastsynctype &&
          event_struct->Event_History_Items[0].subtype != 6 &&
          event_struct->Event_History_Items[0].channel != 0)
      {
        channel = event_struct->Event_History_Items[0].channel;
      }
      else if (source_id != 0)
      {
        long int cur_f = trunk_get_current_freq(opts, state);
        if (cur_f > 0)
        {
          for (int ch = 1; ch < 0x400; ch++)
          {
            if (state->trunk_chan_map[ch] != 0 && labs(state->trunk_chan_map[ch] - cur_f) <= 500L)
            {
              channel = (uint32_t)ch;
              break;
            }
          }
        }
      }
      if (state->nxdn_cipher_type != 0)
        enc = 1;
      alg_id = state->nxdn_cipher_type;
      key_id = state->nxdn_key;

      sys_id1 = state->nxdn_location_site_code;
      sys_id2 = state->nxdn_location_sys_code;
      sys_id3 = state->nxdn_last_ran; //might be an issue on conventional systems that have a different RAN on the tx_rel or idle data bursts

      if (sys_id1)
        sprintf (sysid_string, "NXDN_%d_%d_RAN_%d", sys_id2, sys_id1, sys_id3);
      else sprintf (sysid_string, "NXDN_RAN_%d", sys_id3);
    }

    if (state->lastsynctype == 30 || state->lastsynctype == 31) //YSF Fusion
    {
      source_id = 0;
      if (strncmp(state->ysf_src, "          ", 10) != 0) //if this field does not have ten spaces in it
      {
        for (uint8_t i = 0; i < 11; i++)
          source_id += state->ysf_src[i]; //convert to sum value to make a distinct enough src value
      }

      //WIP: If Text, compile it here (still having issues with an empty txt string making a line break)
      uint8_t k = 0; char ysf_emp[21][21]; memset(ysf_emp, 0, sizeof(ysf_emp));
      if (memcmp(ysf_emp, state->ysf_txt, sizeof(state->ysf_txt)) != 0)
      {
        for (uint8_t i = 4; i < 8; i++)
        {
          for (uint8_t j = 0; j < 20; j++)
          {
            if (state->ysf_txt[i][j] != 0x2A)
              event_struct->Event_History_Items[0].text_message[k++] = state->ysf_txt[i][j];
            else event_struct->Event_History_Items[0].text_message[k++] = 0x20; //space

          }
          event_struct->Event_History_Items[0].text_message[k] = 0; //terminate
        }
      }
      else sprintf (event_struct->Event_History_Items[0].text_message, "%s", "BUMBLEBEETUNA");

      sprintf (sysid_string, "%s", "YSF");

      char temp_str[20];
      memset(temp_str, 0, sizeof(temp_str));

      //set src string as a non-spaced non-garbo char string
      for (uint8_t i = 0; i < 10; i++)
      {
        if (state->ysf_src[i] == 0x20) //spaces to underscore
          temp_str[i] = 0x5F;
        else if (state->ysf_src[i] > 0x20 && state->ysf_src[i] < 0x7F) //copy normal ascii range characters
          temp_str[i] = state->ysf_src[i];
        else if (state->ysf_src[i] == 0) break; //hit the terminator, so stop
        else temp_str[i] = 0x5F; //unknown to underscore
      }
      sprintf (src_str, "%s", temp_str);

      //same for tgt str
      memset(temp_str, 0, sizeof(temp_str));
      for (uint8_t i = 0; i < 10; i++)
      {
        if (state->ysf_tgt[i] == 0x20) //spaces to underscore
          temp_str[i] = 0x5F;
        else if (state->ysf_tgt[i] > 0x20 && state->ysf_tgt[i] < 0x7F) //copy normal ascii range characters
          temp_str[i] = state->ysf_tgt[i];
        else if (state->ysf_tgt[i] == 0) break; //hit the terminator, so stop
        else temp_str[i] = 0x5F; //unknown to underscore
      }
      sprintf (tgt_str, "%s", temp_str);

    }

    if (state->lastsynctype == 8 || state->lastsynctype == 9 || state->lastsynctype == 16 || state->lastsynctype == 17) //M17 STR
    {
      target_id = (uint32_t)state->m17_dst;
      source_id = (uint32_t)state->m17_src;
      sys_id1 = state->m17_can;
      sprintf (sysid_string, "M17_CAN_%d", sys_id1);
      sprintf (src_str, "%s", state->m17_src_csd);
      sprintf (tgt_str, "%s", state->m17_dst_csd);
    }

    if (state->lastsynctype == 41 || state->lastsynctype == 42) //TETRA
    {
      sys_id1 = state->tetra_mcc;
      sys_id2 = state->tetra_mnc;
      sys_id3 = state->tetra_colour_code;
      enc = state->tetra_enc;
      alg_id = state->tetra_enc_alg;
      sprintf (sysid_string, "TETRA_%03u_%04u_CC_%02u", sys_id1, sys_id2, sys_id3);
    }

    if (state->lastsynctype == 6 || state->lastsynctype == 7 || state->lastsynctype == 18 || state->lastsynctype == 19) //DSTAR
    {
      source_id = 0;
      for (uint8_t i = 0; i < 12; i++)
        source_id += state->dstar_src[i]; //convert to sum value to make a distinct enough src value

      //need a strncmp here for 8 spaces in this field first so we don't blip a blank into the event history
      if (strncmp(state->dstar_src, "        ", 8) == 0)
        source_id = 0;

      sprintf (sysid_string, "%s", "DSTAR");

      char temp_str[20];
      memset(temp_str, 0, sizeof(temp_str));

      //set src string as a non-spaced non-garbo char string
      for (uint8_t i = 0; i < 12; i++)
      {
        if (state->dstar_src[i] == 0x20) //spaces to underscore
          temp_str[i] = 0x5F;
        else if (state->dstar_src[i] > 0x20 && state->dstar_src[i] < 0x7F) //copy normal ascii range characters
          temp_str[i] = state->dstar_src[i];
        else if (state->dstar_src[i] == 0) break; //hit the terminator, so stop
        else temp_str[i] = 0x5F; //unknown to underscore
      }
      sprintf (src_str, "%s", temp_str);

      //same for tgt str
      memset(temp_str, 0, sizeof(temp_str));
      for (uint8_t i = 0; i < 8; i++)
      {
        if (state->dstar_dst[i] == 0x20) //spaces to underscore
          temp_str[i] = 0x5F;
        else if (state->dstar_dst[i] > 0x20 && state->dstar_dst[i] < 0x7F) //copy normal ascii range characters
          temp_str[i] = state->dstar_dst[i];
        else if (state->dstar_dst[i] == 0) break; //hit the terminator, so stop
        else temp_str[i] = 0x5F; //unknown to underscore
      }
      sprintf (tgt_str, "%s", temp_str);
    }

    if (state->lastsynctype == 20 || state->lastsynctype == 24 || state->lastsynctype == 21 || state->lastsynctype == 25 || state->lastsynctype == 22 || state->lastsynctype == 26 || state->lastsynctype == 23 || state->lastsynctype == 27) //dPMR
    {
      source_id = 0;
      for (uint8_t i = 0; i < 20; i++)
        source_id += state->dpmr_caller_id[i]; //convert to sum value to make a distinct enough src value

      //need a strncmp here for 8 spaces in this field first so we don't blip a blank into the event history
      if (strncmp(state->dpmr_caller_id, "      ", 6) == 0)
        source_id = 0;

      sprintf (sysid_string, "DPMR_CC_%d", state->dpmr_color_code);

      sprintf (src_str, "%s", state->dpmr_caller_id);
      sprintf (tgt_str, "%s", state->dpmr_target_id);
    }

    if (state->lastsynctype == 14 || state->lastsynctype == 15 || state->lastsynctype == 37 || state->lastsynctype == 38) //EDACS Calls
    {
      source_id = 0;
      if (opts->p25_is_tuned == 1)
      {
        source_id = state->lastsrc;
        channel = state->edacs_tuned_lcn;
      }
      else if (opts->playfiles == 1)
      {
        source_id = state->lastsrc;
        channel = 0; //unknown channel
      }

      sys_id1 = state->edacs_site_id;
      sys_id2 = state->edacs_area_code;
      sys_id3 = state->edacs_sys_id;
      svc_opts = state->edacs_vc_call_type;
      char sup_str[200]; memset (sup_str, 0, sizeof(sup_str));
      sprintf (sup_str, "%s", "_");
      if (svc_opts & 0x02)
        strcat (sup_str, "Digital_");
      else strcat (sup_str, "Analog_");
      if (svc_opts & 0x04)
        strcat (sup_str, "Emergency_");
      if (svc_opts & 0x08)
        strcat (sup_str, "Group_");
      if (svc_opts & 0x10)
        strcat (sup_str, "I_");
      if (svc_opts & 0x20)
        strcat (sup_str, "ALL_");
      if (svc_opts & 0x40)
        strcat (sup_str, "INTER_");
      if (svc_opts & 0x80)
        strcat (sup_str, "TEST_");
      if (svc_opts & 0x100)
        strcat (sup_str, "AGENCY_");
      if (svc_opts & 0x200)
        strcat (sup_str, "FLEET_");
      if (svc_opts & 0x01)
        strcat (sup_str, "Voice_");
      strcat (sup_str, "Call");
      
      sprintf (sysid_string, "EDACS_SITE_%03d", sys_id1);
      strcat (sysid_string, sup_str);

      if (state->ea_mode == 0)
      {
        int afs = state->lasttg;
        sprintf(src_str, "%s", ""); sprintf(tgt_str, "%s", "");
        int a = (afs >> state->edacs_a_shift) & state->edacs_a_mask;
        int f = (afs >> state->edacs_f_shift) & state->edacs_f_mask;
        int s = afs & state->edacs_s_mask;
        sprintf (tgt_str, "%03d_AFS_%02d_%02d%01d", afs, a, f, s);
        if (state->lastsrc != 0x800 && state->lastsrc != 0)
          sprintf (src_str, "LID_%d", state->lastsrc);
        else sprintf (src_str, "LID_UNK");
      }
      
    }

  }

  //if we have a group_array import, search and load it here
  //will search and load both target values, and src values if available
  uint8_t t_name_loaded = 0;
  uint8_t s_name_loaded = 0;
  int8_t eff_gi = state->gi[slot];
  if (eff_gi == -1 && source_id != 0 &&
      event_struct->Event_History_Items[0].source_id == source_id &&
      event_struct->Event_History_Items[0].target_id == target_id &&
      event_struct->Event_History_Items[0].subtype != 6 &&
      (event_struct->Event_History_Items[0].gi == 0 || event_struct->Event_History_Items[0].gi == 1))
  {
    eff_gi = event_struct->Event_History_Items[0].gi;
  }

  if (target_id != 0 && eff_gi != 1)
  {
    for (int i = 0; i < state->group_tally; i++)
    {
      if (state->group_array[i].groupNumber == target_id)
      {
        sprintf (t_name, "%s", state->group_array[i].groupName);
        sprintf (t_mode, "%s", state->group_array[i].groupMode);
        t_name_loaded = 1;
        break;
      }
    }
  }

  if (source_id != 0 && source_id != DMR_CC_GRANT_SRC) //&& state->gi[slot] == 1
  {
    for (int i = 0; i < state->group_tally; i++)
    {
      if (state->group_array[i].groupNumber == source_id &&
          strcmp (state->group_array[i].groupMode, "D") == 0)
      {
        sprintf (s_name, "%s", state->group_array[i].groupName);
        sprintf (s_mode, "%s", state->group_array[i].groupMode);
        s_name_loaded = 1;
        break;
      }
    }
  }

  //system type string (P25, DMR, etc)
  const char * sys_string = "Digital";
  if (state->lastsynctype != -1)
    sys_string = SyncTypes[state->lastsynctype];
  
  //date and time strings
  time_t ev_time = time(NULL);
  if (source_id != 0 && event_struct->Event_History_Items[0].event_time != 0 &&
      event_struct->Event_History_Items[0].source_id == source_id &&
      event_struct->Event_History_Items[0].subtype != 6)
  {
    ev_time = event_struct->Event_History_Items[0].event_time;
  }
  char * timestr = getTimeN(ev_time);
  char * datestr = getDateN(ev_time);

  if (source_id != 0)
  {
    event_struct->Event_History_Items[0].write = 0;
    state->event_history_s[slot].Event_History_Items[0].color_pair = color_pair;
    if (state->lastsynctype != -1)
      event_struct->Event_History_Items[0].systype = state->lastsynctype;
    else event_struct->Event_History_Items[0].systype = 39; //generic digital call
    event_struct->Event_History_Items[0].subtype = subtype; //voice
    event_struct->Event_History_Items[0].gi = eff_gi; //need this add this to link control messages
    event_struct->Event_History_Items[0].sys_id1 = sys_id1;
    event_struct->Event_History_Items[0].sys_id2 = sys_id2;
    event_struct->Event_History_Items[0].sys_id3 = sys_id3;
    event_struct->Event_History_Items[0].sys_id4 = sys_id4;
    event_struct->Event_History_Items[0].sys_id5 = sys_id5;
    event_struct->Event_History_Items[0].enc = enc;
    event_struct->Event_History_Items[0].enc_alg = alg_id;
    event_struct->Event_History_Items[0].enc_key = key_id;
    event_struct->Event_History_Items[0].mi = mi;
    event_struct->Event_History_Items[0].svc = svc_opts;
    event_struct->Event_History_Items[0].source_id = source_id;
    event_struct->Event_History_Items[0].target_id = target_id;
    event_struct->Event_History_Items[0].channel = channel; //need to add this to trunking messages, if tuned from call grant
    if (opts->playfiles == 0 && event_struct->Event_History_Items[0].event_time == 0) //if playing back .mbe files with a time in it, don't set this
      event_struct->Event_History_Items[0].event_time = ev_time;
    sprintf (event_struct->Event_History_Items[0].sysid_string, "%s", sysid_string);
    sprintf (event_struct->Event_History_Items[0].src_str, "%s", src_str);
    sprintf (event_struct->Event_History_Items[0].tgt_str, "%s", tgt_str);

    sprintf (event_struct->Event_History_Items[0].t_name, "%s", t_name);
    sprintf (event_struct->Event_History_Items[0].s_name, "%s", s_name);
    sprintf (event_struct->Event_History_Items[0].t_mode, "%s", t_mode);
    sprintf (event_struct->Event_History_Items[0].s_mode, "%s", s_mode);
    
  }

  //Craft an event string for ncurses event history, and a more complex string for logging
  char event_string[2000]; memset(event_string, 0, sizeof(event_string));

  //WIP: Seperate Voice Call Event Strings when SRC/TGT values are numerical,
  //and a seperate one for when they are string values (M17, YSF, DSTAR, and dPMR, or use special formatting)
  if (state->lastsynctype == 30 || state->lastsynctype == 31) //YSF Fusion //TODO: Data calls dumping a lot of events as VOICE
  {
    //TODO: See if we can add some decoded data as well in the future to an event string
    sprintf (event_string, "%s %s %s TGT: %s SRC: %s ", datestr, timestr, sys_string, state->ysf_tgt, state->ysf_src);
  }
  else if (state->lastsynctype == 16 || state->lastsynctype == 17) //M17
  {
    //TODO: See if we can add some decoded data as well in the future to an event string
    if (state->m17_dst == 0xFFFFFFFFFFFF)
      sprintf (event_string, "%s %s %s TGT: %s SRC: %s CAN: %02d;", datestr, timestr, sys_string, "BROADCAST", state->m17_src_str, state->m17_can);
    else
      sprintf (event_string, "%s %s %s TGT: %s SRC: %s CAN: %02d;", datestr, timestr, sys_string, state->m17_dst_str, state->m17_src_str, state->m17_can);
  }
  else if (state->lastsynctype == 6 || state->lastsynctype == 7 || state->lastsynctype == 18 || state->lastsynctype == 19) //DSTAR
  {
    //TODO: See if we can add some decoded data as well in the future to an event string
    sprintf (event_string, "%s %s %s TGT: %s SRC: %s ", datestr, timestr, sys_string, state->dstar_dst, state->dstar_src);
  }
  else if (state->lastsynctype == 20 || state->lastsynctype == 24 || state->lastsynctype == 21 || state->lastsynctype == 25 || state->lastsynctype == 22 || state->lastsynctype == 26 || state->lastsynctype == 23 || state->lastsynctype == 27) //dPMR
  {
    //TODO: See if we can add some decoded data as well in the future to an event string
    sprintf (event_string, "%s %s %s CC: %02d; TGT: %s; SRC: %s; ", datestr, timestr, sys_string, state->dpmr_color_code, state->dpmr_target_id, state->dpmr_caller_id);
    if (state->dPMRVoiceFS2Frame.Version[0] == 3)
      strcat (event_string, "Scrambler Enc; ");
  }
  else if (state->lastsynctype == 14 || state->lastsynctype == 15 || state->lastsynctype == 37 || state->lastsynctype == 38) //EDACS Calls
  {
    svc_opts = state->edacs_vc_call_type;
    char sup_str[200]; memset (sup_str, 0, sizeof(sup_str));
    sprintf (sup_str, "%s", "");
    if (svc_opts & 0x02)
      strcat (sup_str, "Digital ");
    else strcat (sup_str, "Analog ");
    if (svc_opts & 0x04)
      strcat (sup_str, "Emergency ");
    if (svc_opts & 0x08)
      strcat (sup_str, "Group ");
    if (svc_opts & 0x10)
      strcat (sup_str, "I ");
    if (svc_opts & 0x20)
      strcat (sup_str, "ALL ");
    if (svc_opts & 0x40)
      strcat (sup_str, "INTER ");
    if (svc_opts & 0x80)
      strcat (sup_str, "TEST ");
    if (svc_opts & 0x100)
      strcat (sup_str, "AGENCY ");
    if (svc_opts & 0x200)
      strcat (sup_str, "FLEET ");
    if (svc_opts & 0x01)
      strcat (sup_str, "Voice ");
    strcat (sup_str, "Call");

    if (state->ea_mode == 1)
    {
      sprintf (event_string, "%s %s %s TGT: %07d; SRC: %07d; LCN: %02d; SITE: %d:%d.%04X; %s; ", datestr, timestr, sys_string, target_id, source_id, channel, sys_id1, sys_id2, sys_id3, sup_str);
    }
    else
    {
      int afs = state->lasttg;
      int a = (afs >> state->edacs_a_shift) & state->edacs_a_mask;
      int f = (afs >> state->edacs_f_shift) & state->edacs_f_mask;
      int s = afs & state->edacs_s_mask;
      char afs_str[8];
      getAfsString(state, afs_str, a, f, s);
      char lid_str[20]; memset(lid_str, 0, sizeof(lid_str));
      sprintf(lid_str, "%s", "");
      if (state->lastsrc != 0 && state->lastsrc != 0x800)
        sprintf (lid_str, "LID: %05d;", state->lastsrc);
      else sprintf (lid_str, "LID: __UNK;");

      sprintf (event_string, "%s %s %s AFS: %s (%04d); %s LCN: %02d; Site: %d; %s; ", datestr, timestr, sys_string, afs_str, afs, lid_str, channel, sys_id1, sup_str);
    }
  }
  else if (dmr_is_live_synctype(state->lastsynctype)) //DMR
  {
    char chan_part[40];
    if (dmr_chan_str[0] != '\0')
      snprintf(chan_part, sizeof(chan_part), "%s; ", dmr_chan_str);
    else
      chan_part[0] = '\0';

    const dsd_opts * dmr_fmt_opts = (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 ||
                                     strcmp(state->dmr_branding_sub, "XPT ") == 0 ||
                                     state->dmr_rest_channel > 0) ? NULL : opts;
    char tgt_s[16], src_s[16];
    dmr_format_id(dmr_fmt_opts, target_id, tgt_s, sizeof(tgt_s), -8);
    dmr_format_id(dmr_fmt_opts, source_id, src_s, sizeof(src_s), -8);

    if (source_id == DMR_CC_GRANT_SRC)
    {
      if (sys_id2 <= 15)
      {
        if (sys_id1)
          sprintf (event_string, "%s %s %s TGT: %s; %sCC: %02d; SYS: %X; ", datestr, timestr, sys_string, tgt_s, chan_part, sys_id2, sys_id1);
        else
          sprintf (event_string, "%s %s %s TGT: %s; %sCC: %02d; ", datestr, timestr, sys_string, tgt_s, chan_part, sys_id2);
      }
      else
      {
        if (sys_id1)
          sprintf (event_string, "%s %s %s TGT: %s; %sSYS: %X; ", datestr, timestr, sys_string, tgt_s, chan_part, sys_id1);
        else
          sprintf (event_string, "%s %s %s TGT: %s; %s", datestr, timestr, sys_string, tgt_s, chan_part);
      }
    }
    else if (sys_id2 <= 15)
    {
      if (sys_id1)
        sprintf (event_string, "%s %s %s TGT: %s; SRC: %s; %sCC: %02d; SYS: %X; ", datestr, timestr, sys_string, tgt_s, src_s, chan_part, sys_id2, sys_id1);
      else
        sprintf (event_string, "%s %s %s TGT: %s; SRC: %s; %sCC: %02d; ", datestr, timestr, sys_string, tgt_s, src_s, chan_part, sys_id2);
    }
    else
    {
      if (sys_id1)
        sprintf (event_string, "%s %s %s TGT: %s; SRC: %s; %sSYS: %X; ", datestr, timestr, sys_string, tgt_s, src_s, chan_part, sys_id1);
      else
        sprintf (event_string, "%s %s %s TGT: %s; SRC: %s; %s", datestr, timestr, sys_string, tgt_s, src_s, chan_part);
    }
    if (enc)
      strcat(event_string, "ENC; ");
    if (alg_id != 0)
    {
      char ess_str[30];
      sprintf (ess_str, "ALG: %02X; KID: %02X; ", alg_id, key_id);
      strcat(event_string, ess_str);
    }

    //monitor for misc link control that may set a SO without having SO inside of it,
    //those could cause misc issues here, will need to observe and make adjustments
    if (svc_opts & 0x80)
        strcat (event_string, "Emergency; ");

    if (svc_opts & 0x08)
      strcat (event_string, "Broadcast; ");

    if (svc_opts & 0x04)
      strcat (event_string, "OVCM; ");

    if (eff_gi == 0)
      strcat (event_string, "Group; ");
    else if (eff_gi == 1)
      strcat (event_string, "Private; ");

    if (mfid == 0x10)
    {
      if (svc_opts & 0x20)
        strcat (event_string, "TXI; ");
      else if (svc_opts & 0x10)
        strcat (event_string, "TXI; "); //this is the svc opt bit that tells you when the next VC6 will be pre-empted, but not helpful here
    }

    if ((svc_opts & 0x03) == 0x01)
      strcat (event_string, "Priority 1; ");
    else if ((svc_opts & 0x03) == 0x02)
      strcat (event_string, "Priority 2; ");
    else if ((svc_opts & 0x03) == 0x03)
      strcat (event_string, "Priority 3; ");
    
  }
  else if (state->lastsynctype == 0 || state->lastsynctype == 1 || state->lastsynctype == 35 || state->lastsynctype == 36)
  {
    if (sys_id1)
      sprintf (event_string, "%s %s %s TGT: %08d; SRC: %08d; NAC: %03X; NET_STS: %05X:%03X:%d.%d; ", datestr, timestr, sys_string, target_id, source_id, sys_id3, sys_id1, sys_id2, sys_id4, sys_id5);
    else
      sprintf (event_string, "%s %s %s TGT: %08d; SRC: %08d; NAC: %03X; ", datestr, timestr, sys_string, target_id, source_id, sys_id3);
    if (alg_id != 0 && alg_id != 0x80)
    {
      char ess_str[30];
      sprintf (ess_str, "ENC; ALG: %02X; KID: %04X; ", alg_id, key_id);
      strcat(event_string, ess_str);
    }
    if (svc_opts & 0x80)
      strcat (event_string, "Emergency; ");
    if (eff_gi == 0)
      strcat (event_string, "Group; ");
    else if (eff_gi == 1)
      strcat (event_string, "Private; ");
  }

  else if (state->lastsynctype == 28 || state->lastsynctype == 29)
  {
    char nxdn_chan_part[24];
    if (channel > 0)
      snprintf(nxdn_chan_part, sizeof(nxdn_chan_part), "CH: %u; ", channel);
    else
      nxdn_chan_part[0] = '\0';

    if (sys_id1)
      sprintf (event_string, "%s %s %s TGT: %08d; SRC: %08d; %sRAN: %02d; SYS: %d.%d; ", datestr, timestr, sys_string, target_id, source_id, nxdn_chan_part, sys_id3, sys_id2, sys_id1);
    else
      sprintf (event_string, "%s %s %s TGT: %08d; SRC: %08d; %sRAN: %02d; ", datestr, timestr, sys_string, target_id, source_id, nxdn_chan_part, sys_id3);
    if (enc)
      strcat(event_string, "ENC; ");
    if (alg_id != 0)
    {
      char ess_str[30];
      sprintf (ess_str, "ALG: %d; KID: %02X; ", alg_id, key_id);
      strcat(event_string, ess_str);
    }
    if (eff_gi == 0)
      strcat (event_string, "Group; ");
    else if (eff_gi == 1)
      strcat (event_string, "Private; ");
  }

  if (t_name_loaded)
  {
    char group[420];
    sprintf (group, "TName: %s; Mode: %s; ", t_name, t_mode);
    strcat (event_string, group);
  }
  if (s_name_loaded)
  {
    char private[420];
    sprintf (private, "SName: %s; Mode: %s; ", s_name, s_mode);
    strcat (event_string, private);
  }

  //when trunking or scanning, the frequency changes from call to call, so say which one this call is on
  long int freq = 0;
  if (opts->p25_trunk == 1 || opts->scanner_mode == 1)
  {
    if (dmr_is_live_synctype(state->lastsynctype) && source_id == DMR_CC_GRANT_SRC)
    {
      if (channel > 0 && channel < 0xFFE && state->trunk_chan_map[channel] != 0)
        freq = state->trunk_chan_map[channel];
    }
    else if (opts->audio_in_type == 3) //rtl_dev_tune keeps this at the tuned frequency
      freq = opts->rtlsdr_center_freq;
    else if (opts->use_rigctl == 1 && opts->p25_is_tuned == 1)
      freq = state->p25_vc_freq[0];
  }
  if (freq != 0)
  {
    char freq_str[40];
    sprintf (freq_str, "Freq: %.6lf MHz; ", (double)freq/1000000);
    strcat (event_string, freq_str);
  }

  if (source_id != 0) sprintf (event_struct->Event_History_Items[0].event_string, "%s", event_string);

  if (timestr != NULL)
  {
    free (timestr);
    timestr = NULL;
  }
  if (datestr != NULL)
  {
    free (datestr);
    datestr = NULL;
  }
}

void watchdog_event_datacall (dsd_opts * opts, dsd_state * state, uint32_t src, uint32_t dst, char * data_string, uint8_t slot)
{
  if (dmr_lcn_finder_is_audio_muted(opts))
    return;

  if (slot < 2 &&
      state->event_history_s[slot].Event_History_Items[0].source_id != 0 &&
      state->event_history_s[slot].Event_History_Items[0].subtype != 6)
  {
    uint8_t swrite = (state->lastsynctype == 10 || state->lastsynctype == 11 ||
                      state->lastsynctype == 12 || state->lastsynctype == 13 ||
                      state->lastsynctype == 35 || state->lastsynctype == 36) ? 1 : 0;
    flush_current_event_history(opts, state, slot, swrite, 1);
  }

  uint32_t dchan = 0;
  char dchan_str[32];
  dchan_str[0] = '\0';
  if (dmr_is_live_synctype(state->lastsynctype) && src != 0xFFFFFF)
    dchan = dmr_resolve_event_channel(opts, state, slot, dchan_str, sizeof(dchan_str));

  state->event_history_s[slot].Event_History_Items[0].write = 0;
  if (state->event_history_s[slot].Event_History_Items[0].color_pair == 4) //if not set previously by specific decoder //don't touch this one
    state->event_history_s[slot].Event_History_Items[0].color_pair = 4; //default data color //you can change this one
  state->event_history_s[slot].Event_History_Items[0].systype = state->lastsynctype;
  state->event_history_s[slot].Event_History_Items[0].subtype = 6; //data
  state->event_history_s[slot].Event_History_Items[0].gi = state->gi[slot];
  state->event_history_s[slot].Event_History_Items[0].enc = 0;
  state->event_history_s[slot].Event_History_Items[0].enc_alg = 0;
  state->event_history_s[slot].Event_History_Items[0].enc_key = 0;
  state->event_history_s[slot].Event_History_Items[0].mi = 0;
  state->event_history_s[slot].Event_History_Items[0].svc = 0;
  state->event_history_s[slot].Event_History_Items[0].source_id = src;
  state->event_history_s[slot].Event_History_Items[0].target_id = dst;
  state->event_history_s[slot].Event_History_Items[0].channel = dchan;
  state->event_history_s[slot].Event_History_Items[0].event_time = time(NULL);

  //date and time strings //getTimeN(time(NULL)); //getDateN(time(NULL));
  char * timestr = getTimeN(time(NULL));
  char * datestr = getDateN(time(NULL));

  char event_string[2000]; memset (event_string, 0, sizeof(event_string));
  if (dchan_str[0] != '\0')
    sprintf (event_string, "%s %s %s; ", datestr, timestr, dchan_str);
  else
    sprintf (event_string, "%s %s ", datestr, timestr);
  strcat (event_string, data_string); //may need to check for potential overflow of this
  sprintf (state->event_history_s[slot].Event_History_Items[0].event_string, "%s", event_string); //could change this to a strncpy to prevent potential overflow

  if (timestr != NULL)
  {
    free (timestr);
    timestr = NULL;
  }
  if (datestr != NULL)
  {
    free (datestr);
    datestr = NULL;
  }

  //call alert on data calls
  if (opts->call_alert)
    beeper (opts, state, slot, 80, 20, 3);
}

static void
dmr_eh_replace_id_token (char * str, size_t str_sz, const char * label, const char * new_val)
{
  if (str == NULL || label == NULL || new_val == NULL || str_sz == 0)
    return;
  size_t label_len = strlen (label);
  size_t new_len = strlen (new_val);
  const char * search = str;
  const char * pos = NULL;
  while ((pos = strstr (search, label)) != NULL)
  {
    if (pos == str || pos[-1] == ' ')
      break;
    search = pos + 1;
  }
  if (pos == NULL)
    return;

  const char * val = pos + label_len;
  const char * end = val;
  int dashes = 0;
  while (*end != '\0' && *end != ';' && *end != ' ')
  {
    if (*end >= '0' && *end <= '9')
      ;
    else if (*end == '-' && dashes == 0)
      dashes++;
    else
      return;
    end++;
  }
  if (end == val)
    return;

  size_t prefix_len = (size_t)(val - str);
  size_t suffix_len = strlen (end);
  char tmp[2000];
  if (prefix_len + new_len + suffix_len >= sizeof(tmp) ||
      prefix_len + new_len + suffix_len >= str_sz)
    return;

  memcpy (tmp, str, prefix_len);
  memcpy (tmp + prefix_len, new_val, new_len);
  memcpy (tmp + prefix_len + new_len, end, suffix_len + 1);
  memcpy (str, tmp, prefix_len + new_len + suffix_len + 1);
}

static const char *
dmr_eh_scan_id_token (const char * p)
{
  if (p == NULL)
    return NULL;
  const char * cur = p;
  int dashes = 0;
  while (*cur != '\0')
  {
    if (*cur >= '0' && *cur <= '9')
      ;
    else if (*cur == '-' && cur > p && cur[1] >= '0' && cur[1] <= '9' && dashes == 0)
      dashes++;
    else
      break;
    cur++;
  }
  return (cur > p) ? cur : NULL;
}

static void
dmr_eh_replace_paren_ids (char * str, size_t str_sz, const char * new_src, const char * new_dst)
{
  if (str == NULL || str_sz == 0)
    return;

  char tmp[2000];
  const char * rid = strstr (str, "(RID ");
  if (rid != NULL)
  {
    if (new_src == NULL)
      return;
    const char * val = rid + 5;
    const char * end = dmr_eh_scan_id_token (val);
    if (end != NULL && *end == ')')
    {
      size_t prefix_len = (size_t)(val - str);
      size_t new_len = strlen (new_src);
      size_t suffix_len = strlen (end);
      if (prefix_len + new_len + suffix_len < sizeof(tmp) &&
          prefix_len + new_len + suffix_len < str_sz)
      {
        memcpy (tmp, str, prefix_len);
        memcpy (tmp + prefix_len, new_src, new_len);
        memcpy (tmp + prefix_len + new_len, end, suffix_len + 1);
        memcpy (str, tmp, prefix_len + new_len + suffix_len + 1);
      }
      return;
    }
  }

  for (const char * p = strchr (str, '('); p != NULL; p = strchr (p + 1, '('))
  {
    const char * s1 = p + 1;
    const char * e1 = dmr_eh_scan_id_token (s1);
    if (e1 == NULL || e1[0] != '-' || e1[1] != '>')
      continue;
    const char * s2 = e1 + 2;
    const char * e2 = dmr_eh_scan_id_token (s2);
    if (e2 == NULL || *e2 != ')')
      continue;

    size_t prefix_len = (size_t)(s1 - str);
    const char * tok1 = (new_src != NULL) ? new_src : s1;
    size_t len1 = (new_src != NULL) ? strlen (new_src) : (size_t)(e1 - s1);
    const char * tok2 = (new_dst != NULL) ? new_dst : s2;
    size_t len2 = (new_dst != NULL) ? strlen (new_dst) : (size_t)(e2 - s2);
    size_t suffix_len = strlen (e2);
    size_t total_len = prefix_len + len1 + 2 + len2 + suffix_len;
    if (total_len < sizeof(tmp) && total_len < str_sz)
    {
      memcpy (tmp, str, prefix_len);
      memcpy (tmp + prefix_len, tok1, len1);
      memcpy (tmp + prefix_len + len1, "->", 2);
      memcpy (tmp + prefix_len + len1 + 2, tok2, len2);
      memcpy (tmp + prefix_len + len1 + 2 + len2, e2, suffix_len + 1);
      memcpy (str, tmp, total_len + 1);
    }
    return;
  }
}

static int
dmr_eh_is_decimal_only_data (const char * s)
{
  if (s == NULL)
    return 0;

  // Skip "<date> <time> " and optional "<chan>; " prefix before data_string.
  const char * p = s;
  for (int sp = 0; sp < 2; sp++)
  {
    const char * next = strchr (p, ' ');
    if (next == NULL)
      return 0;
    p = next + 1;
  }
  const char * semi = strstr (p, "; ");
  const char * paren = strchr (p, '(');
  if (semi != NULL && (paren == NULL || semi < paren))
    p = semi + 2;

  static const char * const prefixes[] = {
    "ARS ", "LRRP ", "OTAP ", "TMS ", "ETSI TMS ", "VTX TMS ",
    "Telemetry ", "Batt. Man. ", "JTS ", "SCADA ", "XCMP ",
    "Cellocator ", "ICMP ", "UDP ", "LIP ", "Radio Check ",
    "Call Alert ", "Emergency Alarm ", "MNIS "
  };
  for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++)
  {
    if (strncmp (p, prefixes[i], strlen (prefixes[i])) == 0)
      return 1;
  }
  return 0;
}

void
dmr_event_history_refresh (const dsd_opts * opts, dsd_state * state)
{
  if (state == NULL)
    return;
  int cur_is_cap_xpt = (strcmp (state->dmr_branding_sub, "Cap+ ") == 0 ||
                        strcmp (state->dmr_branding_sub, "XPT ") == 0 ||
                        state->dmr_rest_channel > 0);
  for (int slot = 0; slot < 2; slot++)
  {
    for (int i = 0; i < 255; i++)
    {
      Event_History * ev = &state->event_history_s[slot].Event_History_Items[i];
      if (strncmp (ev->event_string, "BUMBLEBEETUNA", 13) == 0)
        continue;
      if (!dmr_is_live_synctype (ev->systype))
        continue;
      if (ev->source_id == 0xFFFFFF || strstr (ev->event_string, "MNIS ") != NULL)
        continue;
      if (strstr (ev->event_string, "LSN: ") != NULL)
        continue;
      if (cur_is_cap_xpt && strstr (ev->event_string, "SYS: ") == NULL &&
          strstr (ev->event_string, "LPCN: ") == NULL)
        continue;

      int width = (ev->subtype == 6) ? 0 : -8;
      int has_gps = (strncmp (ev->gps_s, "BUMBLEBEETUNA", 13) != 0 &&
                     strstr (ev->gps_s, "MNIS ") == NULL);

      if (ev->target_id > 0 && ev->target_id <= 0xFFFFFU)
      {
        char tgt_s[16], tgt0_s[16];
        dmr_format_id (opts, ev->target_id, tgt_s, sizeof(tgt_s), width);
        dmr_eh_replace_id_token (ev->event_string, sizeof(ev->event_string), "TGT: ", tgt_s);

        dmr_format_id (opts, ev->target_id, tgt0_s, sizeof(tgt0_s), 0);
        if (strncmp (ev->internal_str, "BUMBLEBEETUNA", 13) != 0)
          dmr_eh_replace_id_token (ev->internal_str, sizeof(ev->internal_str), "Target: ", tgt0_s);
        if (has_gps)
          dmr_eh_replace_id_token (ev->gps_s, sizeof(ev->gps_s), "TGT: ", tgt0_s);
      }

      if (ev->source_id > 0 && ev->source_id <= 0xFFFFFU)
      {
        char src_s[16], src0_s[16];
        dmr_format_id (opts, ev->source_id, src_s, sizeof(src_s), width);
        dmr_eh_replace_id_token (ev->event_string, sizeof(ev->event_string), "SRC: ", src_s);

        if (has_gps)
        {
          dmr_format_id (opts, ev->source_id, src0_s, sizeof(src0_s), 0);
          dmr_eh_replace_id_token (ev->gps_s, sizeof(ev->gps_s), "SRC: ", src0_s);
          dmr_eh_replace_id_token (ev->gps_s, sizeof(ev->gps_s), "Source: ", src0_s);
        }
      }

      if (ev->subtype == 6 && !dmr_eh_is_decimal_only_data (ev->event_string))
      {
        char src0_s[16], tgt0_s[16];
        int has_src = (ev->source_id > 0 && ev->source_id <= 0xFFFFFU);
        int has_tgt = (ev->target_id > 0 && ev->target_id <= 0xFFFFFU);
        if (has_src)
          dmr_format_id (opts, ev->source_id, src0_s, sizeof(src0_s), 0);
        if (has_tgt)
          dmr_format_id (opts, ev->target_id, tgt0_s, sizeof(tgt0_s), 0);
        if (has_src || has_tgt)
          dmr_eh_replace_paren_ids (ev->event_string, sizeof(ev->event_string),
                                    has_src ? src0_s : NULL, has_tgt ? tgt0_s : NULL);
      }
    }
  }
}
