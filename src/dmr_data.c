/*
 * Copyright (C) 2010 DSD Author
 * GPG Key ID: 0x3F1D7FD0 (74EF 430D F7F2 0A48 FCE6  F630 FAA2 635D 3F1D 7FD0)
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND ISC DISCLAIMS ALL WARRANTIES WITH
 * REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF MERCHANTABILITY
 * AND FITNESS.  IN NO EVENT SHALL ISC BE LIABLE FOR ANY SPECIAL, DIRECT,
 * INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM
 * LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE
 * OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 * PERFORMANCE OF THIS SOFTWARE.
 */

#include "dsd.h"

void
dmr_data_sync (dsd_opts * opts, dsd_state * state)
{

  int i, dibit;
  int *dibit_p;
  char sync[25];
  char syncdata[48];
  uint8_t cachdata[25];
  UNUSED(syncdata);

  uint8_t burst;
  char info[196];
  unsigned char SlotType[20];
  unsigned int SlotTypeOk;
  uint8_t cach_err = 0;
  int cc_filtered = 0;
  UNUSED(cach_err);

  int cachInterleave[24] =
  {0, 7, 8, 9, 1, 10,
   11, 12, 2, 13, 14,
   15, 3, 16, 4, 17, 18,
   19, 5, 20, 21, 22, 6, 23
  };

  static int * s_prev_payload_p = NULL;
  static uint8_t s_prev_slot = 0;
  static uint8_t s_slot_lock_count = 0;
  static uint8_t s_slot_mismatch_streak = 0;

  int * entry_payload_p = state->dmr_payload_p;
  int track_bs_slot = (state->dmr_stereo == 0 && state->dmr_ms_mode == 0 && opts->dmr_mono == 0);
  long slot_delta = (track_bs_slot && s_prev_payload_p != NULL) ? (long)(entry_payload_p - s_prev_payload_p) : 0;
  int consec_1slot = (slot_delta >= 140 && slot_delta <= 148);
  if (!track_bs_slot)
  {
    s_prev_payload_p = NULL;
    s_slot_lock_count = 0;
    s_slot_mismatch_streak = 0;
  }

  dibit_p = state->dmr_payload_p - 90;

  //collect cach and de-interleave
  for (i = 0; i < 12; i++)
  {
    dibit = *dibit_p;
    dibit_p++;
    if (opts->inverted_dmr == 1)
    {
      dibit = (dibit ^ 2);
    }
    if (state->dmr_stereo == 1)
    {
      dibit = (int)state->dmr_stereo_payload[i];
    }
    else state->dmr_stereo_payload[i] = dibit;

    cachdata[cachInterleave[(i*2)]]   = (1 & (dibit >> 1)); // bit 1
    cachdata[cachInterleave[(i*2)+1]] = (1 & dibit);       // bit 0

  }

  //seperate tact bits from cach
  uint8_t tact_bits[7];
  for (i = 0; i < 7; i++)
  {
    tact_bits[i] = cachdata[i];
  }

  //run hamming on tact bits
  int cach_okay = -1;
  if ( Hamming_7_4_decode (tact_bits) ) cach_okay = 1;
  else
  {
    cach_okay = -1;
    SlotTypeOk = 0;
    if (track_bs_slot && consec_1slot && s_slot_lock_count >= 2)
    {
      s_prev_slot ^= 1;
      s_prev_payload_p = entry_payload_p;
    }
    else if (track_bs_slot)
    {
      s_prev_payload_p = NULL;
      s_slot_lock_count = 0;
      s_slot_mismatch_streak = 0;
    }
    goto END;
  }

  int cach_slot_mismatch = (state->dmr_stereo == 1 && tact_bits[1] != state->currentslot);
  if (track_bs_slot)
  {
    if (consec_1slot)
    {
      uint8_t expected_slot = (uint8_t)(s_prev_slot ^ 1);
      if (tact_bits[1] == expected_slot)
      {
        state->currentslot = tact_bits[1];
        s_prev_slot = tact_bits[1];
        s_prev_payload_p = entry_payload_p;
        if (s_slot_lock_count < 4)
          s_slot_lock_count++;
        s_slot_mismatch_streak = 0;
      }
      else if (s_slot_lock_count >= 2 && s_slot_mismatch_streak == 0)
      {
        cach_slot_mismatch = 1;
        state->currentslot = expected_slot;
        s_prev_slot = expected_slot;
        s_prev_payload_p = entry_payload_p;
        s_slot_mismatch_streak = 1;
      }
      else
      {
        state->currentslot = tact_bits[1];
        s_prev_slot = tact_bits[1];
        s_prev_payload_p = entry_payload_p;
        s_slot_lock_count = 1;
        s_slot_mismatch_streak = 0;
      }
    }
    else
    {
      state->currentslot = tact_bits[1];
      s_prev_slot = tact_bits[1];
      s_prev_payload_p = entry_payload_p;
      s_slot_lock_count = 1;
      s_slot_mismatch_streak = 0;
    }
  }
  else if (state->dmr_stereo == 0)
  {
    state->currentslot = tact_bits[1];
  }
  if (cach_slot_mismatch)
  {
    state->dmr_cach_counter = 0;
  }

  //in the future, maybe we will remove the hard set on this
  if (state->dmr_ms_mode == 1)
  {
    state->currentslot = 0;
  }

  // Current slot - First half - Data Payload - 1st part
  for (i = 0; i < 49; i++)
  {
    dibit = *dibit_p;
    dibit_p++;
    if (opts->inverted_dmr == 1)
    {
      dibit = (dibit ^ 2);
    }
    if (state->dmr_stereo == 1)
    {
      dibit = (int)state->dmr_stereo_payload[i+12];
    }
    else state->dmr_stereo_payload[i+12] = dibit;
    info[2*i]     = (1 & (dibit >> 1));  // bit 1
    info[(2*i)+1] = (1 & dibit);         // bit 0
  }

  // slot type
  dibit = *dibit_p;
  dibit_p++;
  if (opts->inverted_dmr == 1)
  {
    dibit = (dibit ^ 2);
  }
  if (state->dmr_stereo == 1)
  {
    dibit = (int)state->dmr_stereo_payload[61];
  }
  else state->dmr_stereo_payload[61] = dibit;

  SlotType[0] = (1 & (dibit >> 1)); // bit 1
  SlotType[1] = (1 & dibit);        // bit 0

  dibit = *dibit_p;
  dibit_p++;
  if (opts->inverted_dmr == 1)
  {
    dibit = (dibit ^ 2);
  }
  if (state->dmr_stereo == 1)
  {
    dibit = (int)state->dmr_stereo_payload[62];
  }
  else state->dmr_stereo_payload[62] = dibit;

  SlotType[2] = (1 & (dibit >> 1)); // bit 1
  SlotType[3] = (1 & dibit);        // bit 0

  dibit = *dibit_p;
  dibit_p++;
  if (opts->inverted_dmr == 1)
  {
    dibit = (dibit ^ 2);
  }
  if (state->dmr_stereo == 1) //state
  {
    dibit = (int)state->dmr_stereo_payload[63];
  }
  else state->dmr_stereo_payload[63] = dibit;

  SlotType[4]  = (1 & (dibit >> 1)); // bit 1
  SlotType[5]  = (1 & dibit);        // bit 0

  dibit = *dibit_p;
  dibit_p++;
  if (opts->inverted_dmr == 1)
  {
    dibit = (dibit ^ 2);
  }
  if (state->dmr_stereo == 1) //state
  {
    dibit = (int)state->dmr_stereo_payload[64];
  }
  else state->dmr_stereo_payload[64] = dibit;

  SlotType[6]  = (1 & (dibit >> 1)); // bit 1
  SlotType[7]  = (1 & dibit);        // bit 0

  // Parity bit
  dibit = *dibit_p;
  dibit_p++;
  if (opts->inverted_dmr == 1)
  {
    dibit = (dibit ^ 2);
  }
  if (state->dmr_stereo == 1)
  {
    dibit = (int)state->dmr_stereo_payload[65];
  }
  else state->dmr_stereo_payload[65] = dibit;
  SlotType[8] = (1 & (dibit >> 1)); // bit 1
  SlotType[9] = (1 & dibit);        // bit 0

  // signaling data or sync
  for (i = 0; i < 24; i++)
  {
    dibit = *dibit_p;
    dibit_p++;
    if (opts->inverted_dmr == 1)
    {
      dibit = (dibit ^ 2);
    }
    if (state->dmr_stereo == 1)
    {
      dibit = (int)state->dmr_stereo_payload[i+66];
    }
    else state->dmr_stereo_payload[i+66] = dibit;

    syncdata[2*i]     = (1 & (dibit >> 1));  // bit 1
    syncdata[(2*i)+1] = (1 & dibit);         // bit 0
    sync[i] = (dibit | 1) + 48;
  }
  sync[24] = 0;

  if((strcmp (sync, DMR_BS_DATA_SYNC) == 0) )
  {
    if (state->currentslot == 0)
    {
      sprintf(state->slot1light, "[slot1]");
      sprintf(state->slot2light, " slot2 ");
    }
    else
    {
      sprintf(state->slot1light, " slot1 ");
      sprintf(state->slot2light, "[slot2]");
    }
  }

  else if(strcmp (sync, DMR_DIRECT_MODE_TS1_DATA_SYNC) == 0)
  {
    state->currentslot = 0;
    sprintf(state->slot1light, "[sLoT1]");
    sprintf(state->slot2light, "[DMODE]");
  }

  else if(strcmp (sync, DMR_DIRECT_MODE_TS2_DATA_SYNC) == 0)
  {
    state->currentslot = (state->dmr_ms_mode == 1) ? 0 : 1;
    sprintf(state->slot1light, "[DMODE]");
    sprintf(state->slot2light, "[sLoT2]");
  }

  // Slot type - Second part - Parity bit
  for (i = 0; i < 5; i++)
  {
    if (state->dmr_stereo == 0)
    {
      dibit = getDibit(opts, state);
      state->dmr_stereo_payload[i+90] = dibit;
    }
    if (state->dmr_stereo == 1)
    {
      dibit = (int)state->dmr_stereo_payload[i+90];
    }
    SlotType[(i*2) + 10] = (1 & (dibit >> 1)); // bit 1
    SlotType[(i*2) + 11] = (1 & dibit);        // bit 0
  }

  /* Check and correct the SlotType (apply Golay(20,8) FEC check) */

  // golay (20,8) hamming-weight of 6 reliably corrects at most 2 bit-errors
  if( Golay_20_8_decode(SlotType) ) SlotTypeOk = 1;
  else
  {
    SlotTypeOk = 0;
    state->color_code_ok = 0;
    goto END;
  }

  unsigned int decoded_cc = (SlotType[0] << 3) + (SlotType[1] << 2) + (SlotType[2] << 1) + (SlotType[3] << 0);

  if (opts->dmr_cc_filter >= 0 && opts->dmr_cc_filter <= 15 && (int)decoded_cc != opts->dmr_cc_filter)
  {
    trunk_check_rigctl_freq(opts, state);
  }

  if (opts->dmr_cc_filter >= 0 && opts->dmr_cc_filter <= 15 && (int)decoded_cc != opts->dmr_cc_filter)
  {
    cc_filtered = 1;
    if (state->dmr_unconfirmed_sync == 1)
    {
      state->last_cc_sync_time = state->dmr_unconfirmed_cc_sync_time;
      state->last_vc_sync_time = state->dmr_unconfirmed_vc_sync_time;
      state->dmr_unconfirmed_sync = 0;
    }
    if (state->currentslot == 0)
    {
      if (state->dmrburstL == 16) state->dmrburstL = 17;
      if (opts->mbe_out_f != NULL) closeMbeOutFile (opts, state);
      memset (state->f_l4, 0, sizeof(state->f_l4));
      memset (state->s_l4, 0, sizeof(state->s_l4));
      memset (state->s_l4u, 0, sizeof(state->s_l4u));
    }
    else
    {
      if (state->dmrburstR == 16) state->dmrburstR = 17;
      if (opts->mbe_out_fR != NULL) closeMbeOutFileR (opts, state);
      memset (state->f_r4, 0, sizeof(state->f_r4));
      memset (state->s_r4, 0, sizeof(state->s_r4));
      memset (state->s_r4u, 0, sizeof(state->s_r4u));
    }
    state->dmr_cach_counter = 0;
    if (trunk_is_stale_retune_burst((int)decoded_cc))
    {
      goto END;
    }
    state->color_code = decoded_cc;
    if (state->dmr_color_code != (unsigned int)opts->dmr_cc_filter)
      state->dmr_color_code = decoded_cc;
    state->color_code_ok = 1;
    {
      char * timestr = getTimeC();
      if (state->dmr_ms_mode == 0)
        fprintf (stderr, "%s Sync: %sDMR  %s %s ", timestr, (opts->inverted_dmr == 0) ? "+" : "-", state->slot1light, state->slot2light);
      else
        fprintf (stderr, "%s Sync: %sDMR MS/DM MODE/MONO ", timestr, (opts->inverted_dmr == 0) ? "+" : "-");
      if (timestr != NULL)
      {
        free (timestr);
        timestr = NULL;
      }
    }
    fprintf (stderr, "| Color Code=%02d ", state->color_code);
    if (state->dmr_ms_mode && state->dmr_dm_ts)
      fprintf (stderr, "| DCDM TS%d ", state->dmr_dm_ts);
    fprintf (stderr, "[CC FILTER: %02d]\n", opts->dmr_cc_filter);
    goto END;
  }

  (void)trunk_is_stale_retune_burst((int)decoded_cc);
  unsigned int prev_dmr_cc = state->dmr_color_code;
  unsigned int prev_cc = state->color_code;
  unsigned int prev_cc_ok = state->color_code_ok;
  state->dmr_ct_csbk = 0;
  state->color_code = decoded_cc;
  state->dmr_color_code = decoded_cc;
  state->color_code_ok = 1;
  {
    char * timestr = getTimeC();
    if (state->dmr_ms_mode == 0)
      fprintf (stderr, "%s Sync: %sDMR  %s %s ", timestr, (opts->inverted_dmr == 0) ? "+" : "-", state->slot1light, state->slot2light);
    else
      fprintf (stderr, "%s Sync: %sDMR MS/DM MODE/MONO ", timestr, (opts->inverted_dmr == 0) ? "+" : "-");
    if (timestr != NULL)
    {
      free (timestr);
      timestr = NULL;
    }
  }

  state->dmr_unconfirmed_sync = 0;
  state->last_cc_sync_time = time(NULL);

  /* Reconstitute the burst type */
  burst = (uint8_t)((SlotType[4] << 3) + (SlotType[5] << 2) + (SlotType[6] << 1) + SlotType[7]);
  if (state->currentslot == 0) state->dmrburstL = burst;
  if (state->currentslot == 1) state->dmrburstR = burst;
  dmr_lcn_finder_on_burst (opts, state, (uint8_t)(state->currentslot & 1), burst);
  dmr_cc_scan_on_burst (opts, state);
  if (burst != 0x02 && burst != 0x03)
    state->dmr_hangtime[state->currentslot] = 0;
  if (burst != 0x03)
    state->dmr_preamble_time[state->currentslot & 1] = 0;
  if (burst == 0x09)
  {
    if (state->currentslot == 0)
    {
      state->lasttg = 0;
      state->lastsrc = 0;
      state->dmr_so = 0;
      state->dmr_fid = 0;
    }
    else if (state->currentslot == 1)
    {
      state->lasttgR = 0;
      state->lastsrcR = 0;
      state->dmr_soR = 0;
      state->dmr_fidR = 0;
    }
    dmr_talker_alias_reset(state, state->currentslot);
    sprintf (state->call_string[state->currentslot], "%s", "                     "); //21 spaces
    state->gi[state->currentslot] = -1;
    ambe_hw_reset_call(state->currentslot);
  }


  // Current slot - Second Half - Data Payload - 2nd part
  for (i = 0; i < 49; i++)
  {
    if (state->dmr_stereo == 0)
    {
      dibit = getDibit(opts, state);
      state->dmr_stereo_payload[i+95] = dibit;
    }

    if (state->dmr_stereo == 1)
    {
      dibit = (int)state->dmr_stereo_payload[i+95];
    }

    info[(2*i) + 98] = (1 & (dibit >> 1));  // bit 1
    info[(2*i) + 99] = (1 & dibit);         // bit 0
  }

  //
  dmr_data_burst_handler(opts, state, (uint8_t *)info, burst);

  if (state->dmr_ct_csbk && decoded_cc == 15)
  {
    state->dmr_color_code = prev_dmr_cc;
    state->color_code = prev_cc;
    state->color_code_ok = prev_cc_ok;
  }
  state->dmr_ct_csbk = 0;

  //don't run cach on simplex or mono, or if dmr_data_burst_handler just retuned to a new frequency
  if (state->dmr_ms_mode == 0 && opts->dmr_mono == 0 && state->color_code_ok == 1 && !cach_slot_mismatch)
  {
    cach_err = dmr_cach (opts, state, cachdata);
  }

  //ending line break
  fprintf(stderr, "\n");

  END:
  if (SlotTypeOk == 0 || cach_okay != 1)
  {
    if (state->dmr_unconfirmed_sync == 1)
    {
      state->last_cc_sync_time = state->dmr_unconfirmed_cc_sync_time;
      state->last_vc_sync_time = state->dmr_unconfirmed_vc_sync_time;
      state->dmr_unconfirmed_sync = 0;
    }
    state->color_code_ok = 0;
    if (!trunk_is_stale_retune_burst(-1))
    {
      char * timestr = getTimeC();
      if (state->dmr_ms_mode == 0)
        fprintf (stderr, "%s Sync: %sDMR  %s %s ", timestr, (opts->inverted_dmr == 0) ? "+" : "-", state->slot1light, state->slot2light);
      else
        fprintf (stderr, "%s Sync: %sDMR MS/DM MODE/MONO ", timestr, (opts->inverted_dmr == 0) ? "+" : "-");
      if (timestr != NULL)
      {
        free (timestr);
        timestr = NULL;
      }
      if (state->dmr_ms_mode && state->dmr_dm_ts)
        fprintf (stderr, "| DCDM TS%d ", state->dmr_dm_ts);
      fprintf (stderr, "%s", KRED);
      fprintf (stderr, "| CACH/Burst FEC ERR");
      fprintf (stderr, "%s", KNRM);
      fprintf (stderr, "\n");
    }
    dmr_reset_blocks (opts, state); //failsafe to reset all data header and blocks when bad tact or slottype
  }

  // Skip cach (24 bit = 12 dibit) and next slot 1st half (98 + 10 bit = 49 + 5 dibit)
  if (state->dmr_stereo == 0)
  {
    if (opts->use_ncurses_terminal == 1)
    {
      ncursesPrinter(opts, state);
    }
    if (!cc_filtered && !(opts->dmr_cc_filter >= 0 && opts->dmr_cc_filter <= 15 && (SlotTypeOk == 0 || cach_okay != 1)))
    {
      skipDibit (opts, state, 12 + 49 + 5);
    }
  }

  #define CON_TUNEAWAY //disable if any unlock issues noted on the logic

  #ifdef CON_TUNEAWAY
  //simplified, if IDLE condition, drop cc and vc sync time so when RF channel tears down, we go back much quicker
  //NOTE: This was adopted, because going back to the CC early and then to be sent back to the channel grant,
  //only for it to tear down and being sent back to the CC again isn't very efficient for trunk tracking
  //NOTE: This will still leave the tuner in the 'locked' state when tuning a voice channel grant on the CC,
  //and will remain locked until a new voice channel grant is received, but its just asthetic, trying to fix it
  //is too much of a hassle and causes other issues like CC hunting, etc.
  if (opts->p25_trunk == 1 && opts->p25_is_tuned == 1 && state->is_con_plus == 1)
  {
    int clear = 0;
    //IF both slots currently signalling IDLE
    if (state->dmrburstL == 9 && state->dmrburstR == 9) clear = 1;
    if (clear == 1)
    {
      state->last_cc_sync_time = 0;
      state->last_vc_sync_time = 0;
    }
  }
  #endif
}
