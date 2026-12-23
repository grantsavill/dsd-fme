/*-------------------------------------------------------------------------------
* dsd_ncurses_handler.c
* DSD-FME ncurses terminal user input handler
*
* LWVMOBILE
* 2025-05 DSD-FME Florida Man Edition
*-----------------------------------------------------------------------------*/

#include "dsd.h"

void dsd_toggle_signal_inversion(dsd_opts * opts)
{
  if (opts->inverted_dmr == 0)
  {
    opts->inverted_dmr = 1;
    opts->inverted_dpmr = 1;
    opts->inverted_x2tdma = 1;
    opts->inverted_ysf = 1;
    opts->inverted_nxdn = 1;
    opts->inverted_tetra = 1;
  }
  else
  {
    opts->inverted_dmr = 0;
    opts->inverted_dpmr = 0;
    opts->inverted_x2tdma = 0;
    opts->inverted_ysf = 0;
    opts->inverted_nxdn = 0;
    opts->inverted_tetra = 0;
  }
}

void dsd_toggle_encrypted_mute(dsd_opts * opts)
{
  if (opts->unmute_encrypted_p25 == 0 && opts->dmr_mute_encL == 1 && opts->reverse_mute == 0)
  {
    opts->unmute_encrypted_p25 = 1;
    opts->dmr_mute_encL = 0;
    opts->dmr_mute_encR = 0;
    opts->reverse_mute = 1;
  }
  else
  {
    opts->unmute_encrypted_p25 = 0;
    opts->dmr_mute_encL = 1;
    opts->dmr_mute_encR = 1;
    opts->reverse_mute = 0;
  }
}

static int *dsd_get_active_cc_filter(dsd_opts * opts, dsd_state * state, int * max_val, int * cur_val)
{
  int lls = state->lastsynctype;
  if (lls == 41 || lls == 42 || lls == 43 || opts->frame_tetra == 1)
  {
    *max_val = 63;
    *cur_val = (state->tetra_scramb_valid && state->tetra_colour_code <= 63) ? (int)state->tetra_colour_code : -1;
    return &opts->tetra_cc_filter;
  }
  if (lls == 28 || lls == 29 || ((opts->frame_nxdn48 == 1 || opts->frame_nxdn96 == 1) && opts->frame_dmr == 0 && opts->frame_p25p1 == 0 && opts->frame_p25p2 == 0))
  {
    *max_val = 63;
    *cur_val = (state->nxdn_last_ran >= 0 && state->nxdn_last_ran <= 63) ? state->nxdn_last_ran : -1;
    return &opts->nxdn_ran_filter;
  }
  if (lls == 0 || lls == 1 || lls == 35 || lls == 36 || ((opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1) && opts->frame_dmr == 0))
  {
    int nac = (lls == 35 || lls == 36 || state->nac == 0) ? state->p2_cc : state->nac;
    *max_val = 0xFFF;
    *cur_val = (nac >= 0 && nac <= 0xFFF) ? nac : -1;
    return &opts->p25_nac_filter;
  }
  *max_val = 15;
  *cur_val = (state->dmr_color_code <= 15) ? (int)state->dmr_color_code : -1;
  return &opts->dmr_cc_filter;
}

static int
eh_count_populated (const dsd_state * state)
{
  int total = 0;
  if (state->eh_slot == 0 || state->eh_slot == 1)
  {
    for (int k = 1; k < 255; k++)
    {
      if (strncmp("BUMBLEBEETUNA", state->event_history_s[0].Event_History_Items[k].event_string, 13) != 0)
        total++;
      else
        break;
    }
  }
  if (state->eh_slot == 0 || state->eh_slot == 2)
  {
    for (int k = 1; k < 255; k++)
    {
      if (strncmp("BUMBLEBEETUNA", state->event_history_s[1].Event_History_Items[k].event_string, 13) != 0)
        total++;
      else
        break;
    }
  }
  if (total > 254)
    total = 254;
  return total;
}

static int64_t
ncurses_now_ms (void)
{
  struct timespec ts;
  clock_gettime (CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000L);
}

uint8_t ncurses_input_handler(dsd_opts * opts, dsd_state * state, int c)
{

  struct stat st_wav = {0};

  // //debug char value
  // if (c != -1)
  //   fprintf (stderr, "\n User Input: %i / %c ;;", c, c);

  //TEST: Handle Escape Characters
  //if issues arise, just go back to the way it was before
  //this is primarly a fix for scroll wheel activatign the menu
  //and Windows Powershell right-click doing a copy and paste 
  //and sendign tons of garbage getch chars here and changing things
  if (c == '\033')
  {
    int next_c = getch();
    if (next_c == ERR)
    {
      if (opts->analog_only == 1 && state->lcn_freq_count > 0 && scanner_has_selection())
        scanner_clear_selection();
    }
    else
    {
      for (int i = 0; i < 100000 && getch() != ERR; i++)
        ;
    }
    c = -1;
    return 1;
  }

  //keyboard shortcuts - codes same as ascii codes
  static int64_t s_analog_enter_guard_ms = 0;
  if (c == 10 || c == KEY_ENTER) //Return / Enter key: tune selected analog row or open menu
  {
    int64_t now_ms = ncurses_now_ms();
    if (opts->analog_only == 1 && state->lcn_freq_count > 0 && scanner_has_selection())
    {
      scanner_tune_selected (opts, state);
      s_analog_enter_guard_ms = now_ms + 300LL;
      for (int i = 0; i < 64; i++)
      {
        int nxt = getch();
        if (nxt == ERR)
          break;
        if (nxt != 10 && nxt != KEY_ENTER)
        {
          ungetch (nxt);
          break;
        }
      }
    }
    else if (c == 10 && now_ms >= s_analog_enter_guard_ms)
    {
      ncursesMenu (opts, state);
    }
  }

  if (opts->analog_only == 1 && state->lcn_freq_count > 0 &&
      (c == KEY_UP || c == KEY_DOWN || c == KEY_PPAGE || c == KEY_NPAGE))
  {
    for (int i = 0; i < 256; i++)
    {
      int nxt = getch();
      if (nxt == ERR)
        break;
      if (nxt != c)
      {
        ungetch (nxt);
        break;
      }
    }
    int vis = scanner_table_visible_rows();
    if (c == KEY_UP)
      scanner_select_move (opts, state, -1, (int)state->eh_index, vis);
    else if (c == KEY_DOWN)
      scanner_select_move (opts, state, 1, (int)state->eh_index, vis);
    else if (c == KEY_PPAGE)
      scanner_select_move (opts, state, -vis, (int)state->eh_index, vis);
    else if (c == KEY_NPAGE)
      scanner_select_move (opts, state, vis, (int)state->eh_index, vis);
  }

  //use k and l keys to test tg hold toggles on slots 1 and slots 2
  if (c == 107) //'k' key, hold tg on slot 1 for trunking purposes, or toggle analog scan hold
  {
    if (opts->analog_only == 1 && opts->scanner_mode == 1 && state->lcn_freq_count > 0)
    {
      scanner_toggle_hold (opts, state);
    }
    else
    {
      if (state->tg_hold == 0)
        state->tg_hold = state->lasttg;
      else { state->tg_hold = 0; if (opts->audio_out_type != 5) opts->slot_preference = 2; }

      if ( (opts->frame_nxdn48 == 1 || opts->frame_nxdn96 == 1) && (state->tg_hold == 0) )
        state->tg_hold = state->nxdn_last_tg;

      else if (opts->frame_provoice == 1 && state->ea_mode == 0)
        state->tg_hold = state->lastsrc;
    }
  }

  if (c == 108) //'l' key, hold tg on slot 2 for trunking purposes, or lockout analog scan channel
  {
    if (opts->analog_only == 1 && state->lcn_freq_count > 0)
    {
      if (scanner_has_selection())
        scanner_toggle_lockout_freq (opts, state, scanner_get_selected_freq());
      else
        scanner_lockout_current (opts, state);
    }
    else if (state->tg_hold == 0)
      state->tg_hold = state->lasttgR;
    else { state->tg_hold = 0; if (opts->audio_out_type != 5) opts->slot_preference = 2; }
  }

  if (c == 48 || c == 46 || c == 44) //'0', '.', ',' keys: toggle or cycle active access code filter
  {
    int max_val = 15, cur_val = -1;
    int *flt = dsd_get_active_cc_filter(opts, state, &max_val, &cur_val);
    if (c == 48) //'0' key: lock on current value or clear
    {
      if (*flt == -1)
      {
        if (cur_val >= 0 && cur_val <= max_val)
          *flt = cur_val;
      }
      else *flt = -1;
    }
    else if (c == 46) //'.' key: cycle forward (-1 -> 0..max -> -1)
    {
      if (*flt < max_val)
        (*flt)++;
      else *flt = -1;
    }
    else //',' key: cycle backward (-1 -> max..0 -> -1)
    {
      if (*flt == -1)
        *flt = max_val;
      else (*flt)--;
    }
  }

  //toggling when 48k/1 OSS still has some lag -- needed to clear out the buffer when switching
  if (c == 49) // '1' key, toggle slot1 on
  {
    //switching, but want to control each seperately plz
    if (opts->slot1_on == 1)
    {
      opts->slot1_on = 0; if (opts->slot_preference == 0) opts->slot_preference = 2;
      // opts->slot_preference = 1; //slot 2
      //clear any previously buffered audio
      state->audio_out_float_buf_p = state->audio_out_float_buf + 100;
      state->audio_out_buf_p = state->audio_out_buf + 100;
      memset (state->audio_out_float_buf, 0, 100 * sizeof (float));
      memset (state->audio_out_buf, 0, 100 * sizeof (short));
      state->audio_out_idx2 = 0;
      state->audio_out_idx = 0;
    }
    else if (opts->slot1_on == 0)
    {
      opts->slot1_on = 1;
      if (opts->audio_out_type == 5) //OSS 48k/1
      {
        opts->slot_preference = 0; //slot 1
        // opts->slot2_on = 0; //turn off slot 2
      }
    }
  }

  if (c == 50) // '2' key, toggle slot2 on
  {
    //switching, but want to control each seperately plz
    if (opts->slot2_on == 1)
    {
      opts->slot2_on = 0; if (opts->slot_preference == 1) opts->slot_preference = 2;
      // opts->slot_preference = 0; //slot 1
      //clear any previously buffered audio
      state->audio_out_float_buf_pR = state->audio_out_float_bufR + 100;
      state->audio_out_buf_pR = state->audio_out_bufR + 100;
      memset (state->audio_out_float_bufR, 0, 100 * sizeof (float));
      memset (state->audio_out_bufR, 0, 100 * sizeof (short));
      state->audio_out_idx2R = 0;
      state->audio_out_idxR = 0;
    }
    else if (opts->slot2_on == 0)
    {
      opts->slot2_on = 1;
      if (opts->audio_out_type == 5) //OSS 48k/1
      {
        opts->slot_preference = 1; //slot 2
        // opts->slot1_on = 0; //turn off slot 1
      }
    }
  }

  // if (c == 51) //'3' key, toggle slot preference on 48k/1
  // {
  //   if (opts->slot_preference == 1) opts->slot_preference = 0;
  //   else opts->slot_preference = 1;
  // }

  if (c == 51) //'3' key, cycle slot preference
  {
    if (opts->slot_preference == 0 || opts->slot_preference == 1) opts->slot_preference++;
    else opts->slot_preference = 0;
  }

  if (c == 43) //+ key, increment analog SNR squelch or digital audio_gain
  {
    if (opts->analog_only == 1 && opts->audio_in_type == 3 && opts->spyserver_enabled == 1 &&
        opts->rtl_squelch_level <= 0)
    {
      scanner_adjust_analog_snr_thresh (1);
    }
    else if (!ambe_hw_is_gain_bypassed())
    {
      if (opts->audio_gain < 50)
        opts->audio_gain++;

      state->aout_gain = opts->audio_gain;
      state->aout_gainR = opts->audio_gain;

      opts->audio_gainR = opts->audio_gain;
    }
  }

  if (c == 45) //- key, decrement analog SNR squelch or digital audio_gain
  {
    if (opts->analog_only == 1 && opts->audio_in_type == 3 && opts->spyserver_enabled == 1 &&
        opts->rtl_squelch_level <= 0)
    {
      scanner_adjust_analog_snr_thresh (-1);
    }
    else if (!ambe_hw_is_gain_bypassed())
    {
      if (opts->audio_gain > 0)
        opts->audio_gain--;

      state->aout_gain = opts->audio_gain;
      state->aout_gainR = opts->audio_gain;

      //reset to default on 0 for auto
      if (opts->audio_gain == 0)
      {
        state->aout_gain = 25;
        state->aout_gainR = 25;
      }

      opts->audio_gainR = opts->audio_gain;
    }
  }

  if (c == 42) // * key, increment audio_gainA
  {
    if (opts->audio_gainA < 100)
      opts->audio_gainA++;
  }

  if (c == 47) // / key, decrement audio_gainA
  {
    if (opts->audio_gainA > 0)
      opts->audio_gainA--;
  }

  if (c == 120) //'x' key, toggle AMBE hardware vocoder / reconnect
  {
    ambe_hw_toggle(opts, state);
  }

  if (c == 122) //'z' key, toggle payload to console
  {
    if (opts->payload == 1) opts->payload = 0;
    else opts->payload = 1;
  }

  if (c == 99) //'c' key, toggle compact mode
  {
    if (opts->ncurses_compact == 1) opts->ncurses_compact = 0;
    else opts->ncurses_compact = 1;
  }

  if (c == 116) //'t' key, toggle trunking
  {
    if (opts->p25_trunk == 1) opts->p25_trunk = 0;
    else opts->p25_trunk = 1;
  }

  if (c == 121) //'y' key, toggle scanner mode
 {
  if (opts->scanner_mode == 1)
  {
    opts->scanner_mode = 0;
    scanner_clear_hold();
  }
  else
  {
    if (opts->dmr_cc_scan == 1)
      dmr_cc_scan_stop(opts, state);
    if (opts->dmr_lcn_finder == 1)
      dmr_lcn_finder_stop(opts, state);
    scanner_reset_state();
    opts->scanner_mode = 1;
  }
  opts->p25_trunk = 0; //turn off trunking mode
 }

  if (c == 97) //'a' key, toggle call alert beep
  {
    if (opts->call_alert == 1) opts->call_alert = 0;
    else opts->call_alert = 1;
  }

  if (c == 104) //'h' key, cycle history off, short, long, heard
  {
    opts->ncurses_history++;
    opts->ncurses_history %= 4;
    state->eh_index = 0;
  }

  if (c == 113) //'q' key, quit
  {
    exitflag = 1;
  }

  if (c == 52) // '4' key, toggle force privacy key over fid and svc (dmr)
  {
    if (state->forced_alg_id == 1 || state->forced_alg_id == 0x21) state->forced_alg_id = 0;
    else state->forced_alg_id = 1;
  }

  if (c == 54) // '6' key, toggle force rc4 key over missing pi header/late entry
  {
    if (state->forced_alg_id == 1 || state->forced_alg_id == 0x21) state->forced_alg_id = 0;
    else state->forced_alg_id = 0x21;
  }

  if (c == 105) //'i' key, toggle signal inversion on inverted types
  {
    dsd_toggle_signal_inversion(opts);
  }

  if (c == 109 && opts->frame_tetra == 0 && opts->frame_aprs == 0) //'m' key, toggle qpsk/c4fm - everything but phase 2
  {
    if (state->rf_mod == 0)
    {
      opts->mod_c4fm = 0;
      opts->mod_qpsk = 1;
      opts->mod_gfsk = 0;
      state->rf_mod = 1;
      state->samplesPerSymbol = 10;
      state->symbolCenter = 4;
    }
    else
    {
      opts->mod_c4fm = 1;
      opts->mod_qpsk = 0;
      opts->mod_gfsk = 0;
      state->rf_mod = 0;
      state->samplesPerSymbol = 10;
      state->symbolCenter = 4;
    }
  }

  if (c == 77 && opts->frame_tetra == 0 && opts->frame_aprs == 0) //'M' key, toggle qpsk - phase 2 6000 sps
  {
    if (state->rf_mod == 0)
    {
      opts->mod_c4fm = 0;
      opts->mod_qpsk = 1;
      opts->mod_gfsk = 0;
      state->rf_mod = 1;
      state->samplesPerSymbol = 8;
      state->symbolCenter = 3;
    }
    else
    {
      opts->mod_c4fm = 1;
      opts->mod_qpsk = 0;
      opts->mod_gfsk = 0;
      state->rf_mod = 0;
      state->samplesPerSymbol = 8;
      state->symbolCenter = 3;
    }
  }

  if (c == 82) //'R', save symbol capture bin with date/time string as name
  {
    //for filenames (no colons, etc)
    char * timestr = getTime();
    char * datestr = getDate();
    sprintf (opts->symbol_out_file, "%s_%s_dibit_capture.bin", datestr, timestr);
    openSymbolOutFile (opts, state);

    //add a system event to echo in the event history
    state->event_history_s[0].Event_History_Items[0].color_pair = 4;
    char event_str[2000]; memset (event_str, 0, sizeof(event_str));
    sprintf (event_str, "DSD-FME Dibit Capture File Started: %s;", opts->symbol_out_file);
    watchdog_event_datacall (opts, state, 0xFFFFFF, 0xFFFFFF, event_str, 0);
    state->lastsrc = 0; //this could wipe a call src if they hit 'R' while call in slot 1 in progress
    watchdog_event_history(opts, state, 0);
    watchdog_event_current(opts, state, 0);

    //allocated memory pointer needs to be free'd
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
    opts->symbol_out_file_creation_time = time(NULL);
    opts->symbol_out_file_is_auto = 1;
  }

  if (c == 114) //'r' key, retry SpyServer on error or stop capturing symbol capture bin file
  {
    #ifdef USE_RTLSDR
    if (opts->spyserver_enabled == 1 && spyserver_get_error(NULL, 0, NULL, NULL))
    {
      spyserver_retry_now();
      return 0;
    }
    #endif
    if (opts->symbol_out_f)
    {
      closeSymbolOutFile (opts, state);
      sprintf (opts->audio_in_dev, "%s", opts->symbol_out_file);

      //add a system event to echo in the event history
      state->event_history_s[0].Event_History_Items[0].color_pair = 4;
      char event_str[2000]; memset (event_str, 0, sizeof(event_str));
      sprintf (event_str, "DSD-FME Dibit Capture File  Closed: %s;", opts->symbol_out_file);
      watchdog_event_datacall (opts, state, 0xFFFFFF, 0xFFFFFF, event_str, 0);
      state->lastsrc = 0; //this could wipe a call src if they hit 'R' while call in slot 1 in progress
      watchdog_event_history(opts, state, 0);
      watchdog_event_current(opts, state, 0);

    }
    opts->symbol_out_file_is_auto = 0;
  }

  if (c == 32 && opts->analog_only == 1 && state->lcn_freq_count > 0 && scanner_has_selection())
  {
    scanner_tune_selected (opts, state);
    return 0;
  }

 #ifdef __CYGWIN__
 //do nothing
 #else
 if (c == 32) //'space bar' replay last bin file (rework to do wav files too?)
 {
  struct stat stat_buf;
  if (stat(opts->audio_in_dev, &stat_buf) != 0)
  {
    fprintf (stderr,"Error, couldn't open %s\n", opts->audio_in_dev);
    goto SKIPR;
  }
  if (S_ISREG(stat_buf.st_mode))
  {
    opts->symbolfile = fopen(opts->audio_in_dev, "r");
    opts->audio_in_type = 4; //symbol capture bin files
  }
  SKIPR: ; //do nothing
 }
 #endif

 if (c == 80) //'P' key - start per call wav files //TODO: Fix
 {
  if (opts->analog_only == 1)
  {
    if (opts->dmr_stereo_wav == 0 && opts->static_wav_file == 0)
    {
      char wav_file_directory[1024];
      sprintf (wav_file_directory, "%s", opts->wav_out_dir);
      wav_file_directory[1023] = '\0';
      if (stat(wav_file_directory, &st_wav) == -1)
      {
        fprintf (stderr, "%s wav file directory does not exist\n", wav_file_directory);
        fprintf (stderr, "Creating directory %s to save decoded wav files\n", wav_file_directory);
        mkdir(wav_file_directory, 0700);
      }
      fprintf (stderr,"\n Per Call Wav File Enabled to Directory: %s;.\n", opts->wav_out_dir);
      srand(time(NULL));
      opts->dmr_stereo_wav = 1;
    }
  }
  else if (opts->dmr_stereo_wav == 0 && opts->static_wav_file == 0)
  {
    char wav_file_directory[1024];
    sprintf (wav_file_directory, "%s", opts->wav_out_dir);
    wav_file_directory[1023] = '\0';
    if (stat(wav_file_directory, &st_wav) == -1)
    {
      fprintf (stderr, "%s wav file directory does not exist\n", wav_file_directory);
      fprintf (stderr, "Creating directory %s to save decoded wav files\n", wav_file_directory);
      mkdir(wav_file_directory, 0700);
    }
    fprintf (stderr,"\n Per Call Wav File Enabled to Directory: %s;.\n", opts->wav_out_dir);
    srand(time(NULL)); //seed random for filenames (so two filenames aren't the exact same datetime string on initailization)
    opts->wav_out_f  = open_wav_file(opts->wav_out_dir, opts->wav_out_file, 8000, 0);
    opts->wav_out_fR = open_wav_file(opts->wav_out_dir, opts->wav_out_fileR, 8000, 0);
    opts->dmr_stereo_wav = 1;
  }
 }

  if (c == 112) //'p' key - stop all per call wav files //TODO: Fix
  {
    //TODO: Add Closing of RAW files as well?
    analog_wav_close (opts, state);
    if (opts->frame_tetra == 1) tetra_release_voice_slot(opts, state, 1);
    opts->wav_out_f = close_and_rename_wav_file(opts->wav_out_f, opts->wav_out_file, opts->wav_out_dir, opts->wav_custom_tag, &state->event_history_s[0]);
    opts->wav_out_fR = close_and_rename_wav_file(opts->wav_out_fR, opts->wav_out_fileR, opts->wav_out_dir, opts->wav_custom_tag, &state->event_history_s[1]);
    opts->wav_out_file[0] = 0; //Bugfix for decoded wav file display after disabling
    opts->wav_out_fileR[0] = 0;
    opts->dmr_stereo_wav = 0;
  }

  //
  #ifdef __CYGWIN__ //this might be okay on Aero as well, will need to look into and/or test
  //
  #else
  if (c == 115) //'s' key, stop playing wav or symbol in files
  {
    if (opts->symbolfile != NULL)
    {
      if (opts->audio_in_type == 4)
      {
        fclose(opts->symbolfile);
      }
    }

    if (opts->audio_in_type == 2) //wav input file
    {
      sf_close(opts->audio_in_file);
    }

    if (opts->audio_out_type == 0)
    {
      opts->audio_in_type = 0;
      openPulseInput(opts);
    }
    else opts->audio_in_type = 5; //exitflag = 1;

  }
  #endif

  //makes buzzing sound when locked out in new audio config and short, probably something to do with processaudio running or not running
  if (state->lasttg != 0 && opts->frame_provoice != 1 && c == 33) //SHIFT+'1' key (exclamation point), lockout slot 1 or conventional tg from tuning/playback during session
  {
    state->group_array[state->group_tally].groupNumber = state->lasttg;
    sprintf (state->group_array[state->group_tally].groupMode, "%s", "B");
    sprintf (state->group_array[state->group_tally].groupName, "%s", "LOCKOUT");
    state->group_tally++;

    sprintf (state->event_history_s[0].Event_History_Items[0].internal_str, "Target: %d has been locked out; User Lock Out.", state->lasttg);
    watchdog_event_current(opts, state, 0);
    sprintf (state->call_string[0], "%s", "                     "); //21 spaces

    //if we have an opened group file, let's write a group lock out into it to make it permanent
    if (opts->group_in_file[0] != 0) //file is available
    {
      FILE * pFile; //file pointer
      //open file by name that is supplied in the ncurses terminal, or cli
      pFile = fopen (opts->group_in_file, "a");
      if (pFile != NULL)
      {
        fprintf (pFile, "%d,B,LOCKOUT,%02X\n", state->lasttg, state->payload_algid);
        fclose (pFile);
      }
    }

    //extra safeguards due to sync issues with NXDN
    memset (state->nxdn_sacch_frame_segment, 1, sizeof(state->nxdn_sacch_frame_segment));
    memset (state->nxdn_sacch_frame_segcrc, 1, sizeof(state->nxdn_sacch_frame_segcrc));

    dmr_active_channel_clear (state);

    //reset dmr blocks
    dmr_reset_blocks (opts, state);

    //zero out additional items
    state->lasttg = 0;
    state->lasttgR = 0;
    state->lastsrc = 0;
    state->lastsrcR = 0;
    state->dmr_bcast_tg[0] = state->dmr_bcast_tg[1] = 0;
    state->dmr_hangtime[0] = state->dmr_hangtime[1] = 0;
    state->dmr_so = 0;
    state->dmr_soR = 0;
    state->dmr_fid = 0;
    state->dmr_fidR = 0;
    sprintf (state->call_string[0], "%s", "                     "); //21 spaces
    sprintf (state->call_string[1], "%s", "                     "); //21 spaces
    state->payload_algid = 0;
    state->payload_algidR = 0;
    state->payload_keyid = 0;
    state->payload_keyidR = 0;
    state->payload_mi = 0;
    state->payload_miR = 0;
    state->payload_miP = 0;
    state->payload_miN = 0;
    opts->p25_is_tuned = 0;
    state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;

    //tune back to the control channel -- NOTE: Doesn't work correctly on EDACS Analog Voice
    //RIGCTL
    if (opts->p25_trunk == 1 && opts->use_rigctl == 1)
    {
      //drop all items (failsafe)
      noCarrier(opts, state);
      if (opts->setmod_bw != 0 )  SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
      SetFreq(opts->rigctl_sockfd, state->p25_cc_freq);
    }

    //rtl
    #ifdef USE_RTLSDR
    if (opts->p25_trunk == 1 && opts->audio_in_type == 3)
    {
      //drop all items (failsafe)
      noCarrier(opts, state);
      rtl_dev_tune (opts, state->p25_cc_freq);
    }
    #endif

    state->last_cc_sync_time = time(NULL);

    //if P25p2 VCH and going back to P25p1 CC, flip symbolrate
    if (opts->frame_tetra == 1) { tetra_release_voice_slot(opts, state, 1); tetra_reset_state(state); }
    if (state->p25_cc_is_tdma == 0 && (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1))
    {
      state->samplesPerSymbol = 10;
      state->symbolCenter = 4;
    }

  }
  else if (opts->analog_only == 1 && state->lcn_freq_count > 0 && c == 33) //SHIFT+'1' lockout analog channel
  {
    if (scanner_has_selection())
      scanner_toggle_lockout_freq (opts, state, scanner_get_selected_freq());
    else
      scanner_lockout_current (opts, state);
  }

  if (state->lasttgR != 0 && opts->frame_provoice != 1 && c == 64) //SHIFT+'2' key (@ at sign), lockout slot 2 tdma tgR from tuning/playback during session
  {
    state->group_array[state->group_tally].groupNumber = state->lasttgR;
    sprintf (state->group_array[state->group_tally].groupMode, "%s", "B");
    sprintf (state->group_array[state->group_tally].groupName, "%s", "LOCKOUT");
    state->group_tally++;

    sprintf (state->event_history_s[1].Event_History_Items[0].internal_str, "Target: %d has been locked out; User Lock Out.", state->lasttgR);
    watchdog_event_current(opts, state, 1);
    sprintf (state->call_string[1], "%s", "                     "); //21 spaces

    //if we have an opened group file, let's write a group lock out into it to make it permanent
    if (opts->group_in_file[0] != 0) //file is available
    {
      FILE * pFile; //file pointer
      //open file by name that is supplied in the ncurses terminal, or cli
      pFile = fopen (opts->group_in_file, "a");
      if (pFile != NULL)
      {
        fprintf (pFile, "%d,B,LOCKOUT,%02X\n", state->lasttgR, state->payload_algidR);
        fclose (pFile);
      }
    }

    //extra safeguards due to sync issues with NXDN
    memset (state->nxdn_sacch_frame_segment, 1, sizeof(state->nxdn_sacch_frame_segment));
    memset (state->nxdn_sacch_frame_segcrc, 1, sizeof(state->nxdn_sacch_frame_segcrc));

    dmr_active_channel_clear (state);

    //reset dmr blocks
    dmr_reset_blocks (opts, state);

    //zero out additional items
    state->lasttg = 0;
    state->lasttgR = 0;
    state->lastsrc = 0;
    state->lastsrcR = 0;
    state->dmr_bcast_tg[0] = state->dmr_bcast_tg[1] = 0;
    state->dmr_hangtime[0] = state->dmr_hangtime[1] = 0;
    state->dmr_so = 0;
    state->dmr_soR = 0;
    state->dmr_fid = 0;
    state->dmr_fidR = 0;
    sprintf (state->call_string[0], "%s", "                     "); //21 spaces
    sprintf (state->call_string[1], "%s", "                     "); //21 spaces
    state->payload_algid = 0;
    state->payload_algidR = 0;
    state->payload_keyid = 0;
    state->payload_keyidR = 0;
    state->payload_mi = 0;
    state->payload_miR = 0;
    state->payload_miP = 0;
    state->payload_miN = 0;
    opts->p25_is_tuned = 0;
    state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;

    //tune back to the control channel -- NOTE: Doesn't work correctly on EDACS Analog Voice
    //RIGCTL
    if (opts->p25_trunk == 1 && opts->use_rigctl == 1)
    {
      //drop all items (failsafe)
      noCarrier(opts, state);
      if (opts->setmod_bw != 0 )  SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
      SetFreq(opts->rigctl_sockfd, state->p25_cc_freq);
    }

    //rtl
    #ifdef USE_RTLSDR
    if (opts->p25_trunk == 1 && opts->audio_in_type == 3)
    {
      //drop all items (failsafe)
      noCarrier(opts, state);
      rtl_dev_tune (opts, state->p25_cc_freq);
    }
    #endif

    state->last_cc_sync_time = time(NULL);

    //if P25p2 VCH and going back to P25p1 CC, flip symbolrate
    if (opts->frame_tetra == 1) { tetra_release_voice_slot(opts, state, 1); tetra_reset_state(state); }
    if (state->p25_cc_is_tdma == 0 && (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1))
    {
      state->samplesPerSymbol = 10;
      state->symbolCenter = 4;
    }

  }

  if (opts->p25_trunk == 1 && c == 119) //'w' key, toggle white list/black list mode
  {
    if (opts->trunk_use_allow_list == 1) opts->trunk_use_allow_list = 0;
    else opts->trunk_use_allow_list = 1;
  }

  if (opts->p25_trunk == 1 && c == 117) //'u' key, toggle tune private calls
  {
    if (opts->trunk_tune_private_calls == 1) opts->trunk_tune_private_calls = 0;
    else opts->trunk_tune_private_calls = 1;
  }

  if (opts->analog_only == 1 && state->lcn_freq_count > 0 && opts->p25_trunk == 0 && c == 117) //'u' undo last analog lockout
  {
    scanner_unlock_last (opts, state);
  }

  if (opts->analog_only == 1 && state->lcn_freq_count > 0 && c == 85) //'U' clear all analog lockouts
  {
    scanner_unlock_all (opts, state);
  }

  if (opts->p25_trunk == 1 && c == 100) //'d' key, toggle tune data calls
  {
    if (opts->trunk_tune_data_calls == 1) opts->trunk_tune_data_calls = 0;
    else opts->trunk_tune_data_calls = 1;
  }

  if (opts->p25_trunk == 1 && opts->frame_tetra == 0 && c == 101) //'e' key, toggle tune enc calls (P25 only on certain grants)
  {
    if (opts->trunk_tune_enc_calls == 1) opts->trunk_tune_enc_calls = 0;
    else opts->trunk_tune_enc_calls = 1;
  }

  if (c == 69 || ((opts->p25_trunk == 0 || opts->frame_tetra == 1) && c == 101)) //'E' key (or 'e' when not trunking), toggle muting encrypted traffic
  {
    dsd_toggle_encrypted_mute(opts);
  }

  if (opts->p25_trunk == 1 && c == 84) //'T' key, toggle tune group calls
  {
    if (opts->trunk_tune_group_calls == 1) opts->trunk_tune_group_calls = 0;
    else opts->trunk_tune_group_calls = 1;
  }

  if (c == 70) //'F' key - rescan LCNs while in LCN Finder, else toggle aggressive sync/crc failure/ras
  {
    if (opts->dmr_lcn_finder == 1)
      dmr_lcn_finder_rescan(opts, state);
    else if (opts->aggressive_framesync == 0)
      opts->aggressive_framesync = 1;
    else
      opts->aggressive_framesync = 0;
  }

  if (c == 102) //'f' key - toggle DMR LCN Finder
  {
    dmr_lcn_finder_toggle(opts, state);
  }

  if (c == 111) //'o' key - toggle passive Multi-CC Network Survey (--cc-scan)
  {
    dmr_cc_scan_toggle(opts, state);
  }

  if (c == 79 && opts->dmr_cc_scan == 1) //'O' key - rediscover CCs while in CC Scan
  {
    dmr_cc_scan_rediscover(opts, state);
  }

  if (c == 73) //'I' key - toggle MPT1327 Prefix-Ident DMR ID display (--mpt-id)
  {
    opts->dmr_mpt_id = (opts->dmr_mpt_id == 0) ? 1 : 0;
    dmr_t3_active_refresh(opts, state);
    dmr_event_history_refresh(opts, state);
  }

  if (c == 68) //'D' key - Reset DMR Site Parms/Call Strings, etc.
  {
    //dmr trunking/ncurses stuff
    state->dmr_rest_channel = -1; //init on -1
    state->dmr_mfid = -1; //
    trunk_reset_dmr_channel_state();

    //dmr mfid branding and site parms
    sprintf(state->dmr_branding_sub, "%s", "");
    sprintf(state->dmr_branding, "%s", "");
    sprintf (state->dmr_site_parms, "%s", "");
    state->dmr_t3_syscode = 0;
    state->dmr_is_ras = 0;
    state->dmr_ras_status = 0;
    ras_clear_auto_key(state);
    state->dmr_t3_net_key = 0;
    state->dmr_t3_seen_count = 0;
    state->dmr_t3_auto_n = 0;
    state->dmr_neighbor_count = 0;
    dmr_active_channel_clear (state);
    dmr_known_channels_clear (state);
    state->dmr_egps_time = 0;
    state->dmr_egps_slot_time[0] = 0;
    state->dmr_egps_slot_time[1] = 0;
    state->dmr_egps_flags = 0;
    state->dmr_egps_flags_time = 0;

    //DMR Location Area - DMRLA B***S***
    opts->dmr_dmrla_is_set = 0;
    opts->dmr_dmrla_n = 0;

    //reset NXDN info
    state->nxdn_location_site_code = 0;
    state->nxdn_location_sys_code = 0;
    sprintf (state->nxdn_location_category, "%s", " ");

    state->nxdn_last_ran = -1; //0
    state->nxdn_ran = 0; //0

    state->nxdn_rcn = 0;
    state->nxdn_base_freq = 0;
    state->nxdn_step = 0;
    state->nxdn_bw = 0;

    //reset TETRA site/cell and slot info
    tetra_release_voice_slot(opts, state, 1);
    tetra_reset_state(state);

    //reset APRS call info
    if (opts->frame_aprs == 1)
      aprs_init_state(state);

  }

  if (c == 110) //'n' key - cycle DMRLA n value (Auto -> 0..max_n -> Auto)
  {
    uint16_t dummy_net = 0, cur_site = 0, max_n = 10;
    if (state->dmr_t3_syscode != 0 || strncmp (state->dmr_site_parms, "TIII", 4) == 0)
    {
      dmr_parse_t3_syscode ((uint16_t)state->dmr_t3_syscode, &dummy_net, &cur_site, &max_n, NULL, 0);
      uint16_t max_site = cur_site;
      if (state->dmr_t3_syscode != 0)
      {
        for (uint8_t i = 0; i < state->dmr_neighbor_count; i++)
        {
          uint16_t nb_net = 0, nb_site = 0, nb_def_n = 1;
          dmr_parse_t3_syscode (state->dmr_neighbors[i], &nb_net, &nb_site, &nb_def_n, NULL, 0);
          if (nb_site > max_site)
            max_site = nb_site;
        }
      }
      while (max_n > 1 && (max_site >> (max_n - 1)) == 0)
        max_n--;
    }

    if (opts->dmr_dmrla_is_set == 0)
    {
      opts->dmr_dmrla_is_set = 1;
      opts->dmr_dmrla_n = 0;
    }
    else if (opts->dmr_dmrla_n < max_n)
    {
      opts->dmr_dmrla_n++;
    }
    else
    {
      opts->dmr_dmrla_is_set = 0;
      opts->dmr_dmrla_n = 0;
    }
    dmr_refresh_t3_site_parms (opts, state);
  }

  //Debug/Troubleshooting Option
  if (c == 90) //'Z' key - Simulate NoCarrier/No VC/CC sync to zero out more stuff (capital Z)
  {
    // opts->p25_is_tuned = 0;
    state->last_cc_sync_time = 0;
    state->last_vc_sync_time = 0;
    noCarrier(opts, state);
  }

  if (c == 93) //']' key - increment event history / last heard / analog scan indexer
  {
    if (opts->analog_only == 1 && state->lcn_freq_count > 0)
    {
      scanner_clear_selection();
      if ((int)state->eh_index + scanner_table_visible_rows() < scanner_table_row_count() &&
          state->eh_index < 254)
        state->eh_index++;
    }
    else if (opts->ncurses_history == 3)
    {
      int lh_cnt = last_heard_count();
      int lh_vis = last_heard_visible_rows();
      if ((int)state->eh_index + lh_vis < lh_cnt)
        state->eh_index++;
    }
    else if (opts->ncurses_history == 1 || opts->ncurses_history == 2)
    {
      int eh_cnt = eh_count_populated(state);
      int eh_vis = ncurses_eh_visible_rows();
      if ((int)state->eh_index + eh_vis < eh_cnt && state->eh_index < 254)
        state->eh_index++;
    }
  }

  if (c == 91) //'[' key - decrement event history / last heard indexer
  {
    if (opts->analog_only == 1 && state->lcn_freq_count > 0)
      scanner_clear_selection();
    if (state->eh_index > 0)
      state->eh_index--;
  }

  if (c == 92) //'\' key - cycle Last Heard sort, analog scan sort, or Event History slot, and reset eh_index
  {
    if (opts->analog_only == 1 && state->lcn_freq_count > 0)
      scanner_cycle_sort();
    else if (opts->ncurses_history == 3)
      last_heard_cycle_sort();
    else
      state->eh_slot = (state->eh_slot + 1) % 3;
    state->eh_index = 0;
  }

  //attempt retry to TCP Audio server
  if (c == 56) // '8' key, try audio in type 8 (TCP Audio Server connection) using defaults OR whatever the user last specified
  {

    opts->tcp_sockfd = Connect(opts->tcp_hostname, opts->tcp_portno);
    if (opts->tcp_sockfd != 0)
    {
      //reset audio input stream
      opts->audio_in_file_info = calloc(1, sizeof(SF_INFO));
      opts->audio_in_file_info->samplerate=opts->wav_sample_rate;
      opts->audio_in_file_info->channels=1;
      opts->audio_in_file_info->seekable=0;
      opts->audio_in_file_info->format=SF_FORMAT_RAW|SF_FORMAT_PCM_16|SF_ENDIAN_LITTLE;
      opts->tcp_file_in = sf_open_fd(opts->tcp_sockfd, SFM_READ, opts->audio_in_file_info, 0);

      if(opts->tcp_file_in == NULL)
      {
        fprintf(stderr, "Error, couldn't Connect to TCP with libsndfile: %s\n", sf_strerror(NULL));
      }
      else
      {
        //close pulse input if it is currently open
        if (opts->audio_in_type == 0) closePulseInput(opts);
        fprintf (stderr, "TCP Socket Connected Successfully.\n");
        opts->audio_in_type = 8;
        if (opts->rigctl_mirror == 1 && opts->rigctl_sockfd > 0)
          rigctl_mirror_to_primary(opts);
      }
    }
    else fprintf (stderr, "TCP Socket Connection Error.\n");
  }

  if (c == 57) //'9' key, try rigctl connection with default values
  {
    if (opts->rigctl_sockfd > 0)
    {
      close(opts->rigctl_sockfd);
      opts->rigctl_sockfd = 0;
    }
    //use same or last specified host for TCP audio sink for connection
    if (opts->audio_in_type == 8 && !opts->rigctl_host_set)
      memcpy (opts->rigctlhostname, opts->tcp_hostname, sizeof (opts->rigctlhostname) );
    if (opts->rigctlportno > 0 && opts->rigctlportno <= 65535)
      opts->rigctl_sockfd = Connect(opts->rigctlhostname, opts->rigctlportno);
    if (opts->rigctl_sockfd != 0)
    {
      if (opts->audio_in_type == 3)
      {
        rigctl_mirror_init(opts);
        if (opts->rtlsdr_center_freq > 0)
          rigctl_mirror_tune(opts, (long int)opts->rtlsdr_center_freq);
      }
      else
      {
        opts->use_rigctl = 1;
        trunk_init_access_code_lookup(opts, state);
      }
    }
    else
    {
      opts->use_rigctl = 0;
      opts->rigctl_mirror = 0;
      opts->rigctl_mirror_last_freq = 0;
    }
  }

  //if trunking and user wants to just go back to the control channel and skip this call
  if (opts->p25_trunk == 1 && state->p25_cc_freq != 0 && c == 67) //Capital C key - Return to CC
  {

    //extra safeguards due to sync issues with NXDN
    memset (state->nxdn_sacch_frame_segment, 1, sizeof(state->nxdn_sacch_frame_segment));
    memset (state->nxdn_sacch_frame_segcrc, 1, sizeof(state->nxdn_sacch_frame_segcrc));

    dmr_active_channel_clear (state);

    //reset dmr blocks
    dmr_reset_blocks (opts, state);

    //zero out additional items
    state->lasttg = 0;
    state->lasttgR = 0;
    state->lastsrc = 0;
    state->lastsrcR = 0;
    state->dmr_bcast_tg[0] = state->dmr_bcast_tg[1] = 0;
    state->dmr_hangtime[0] = state->dmr_hangtime[1] = 0;
    state->dmr_egps_time = 0;
    state->dmr_egps_slot_time[0] = 0;
    state->dmr_egps_slot_time[1] = 0;
    state->dmr_egps_flags = 0;
    state->dmr_egps_flags_time = 0;
    state->dmr_so = 0;
    state->dmr_soR = 0;
    state->dmr_fid = 0;
    state->dmr_fidR = 0;
    sprintf (state->call_string[0], "%s", "                     "); //21 spaces
    sprintf (state->call_string[1], "%s", "                     "); //21 spaces
    state->payload_algid = 0;
    state->payload_algidR = 0;
    state->payload_keyid = 0;
    state->payload_keyidR = 0;
    state->payload_mi = 0;
    state->payload_miR = 0;
    state->payload_miP = 0;
    state->payload_miN = 0;
    opts->p25_is_tuned = 0;
    state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
    state->gi[0] = -1;
    state->gi[1] = -1;

    //tune back to the control channel -- NOTE: Doesn't work correctly on EDACS Analog Voice
    //RIGCTL
    if (opts->p25_trunk == 1 && opts->use_rigctl == 1)
    {
      if (opts->setmod_bw != 0 )  SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
      SetFreq(opts->rigctl_sockfd, state->p25_cc_freq);
    }

    //rtl
    #ifdef USE_RTLSDR
    if (opts->p25_trunk == 1 && opts->audio_in_type == 3) rtl_dev_tune (opts, state->p25_cc_freq);
    #endif

    state->last_cc_sync_time = time(NULL);

    //if P25p2 VCH and going back to P25p1 CC, flip symbolrate
    if (opts->frame_tetra == 1) { tetra_release_voice_slot(opts, state, 1); tetra_reset_state(state); }
    if (state->p25_cc_is_tdma == 0 && (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1))
    {
      state->samplesPerSymbol = 10;
      state->symbolCenter = 4;
    }

    //if P25p1 Data Revert on P25p2 TDMA CC, flip symbolrate
    if (state->p25_cc_is_tdma == 1 && (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1))
    {
      state->samplesPerSymbol = 8;
      state->symbolCenter = 3;
    }

    fprintf (stderr, "\n User Activated Return to CC; \n ");

  }

  //if trunking or scanning, manually cycle forward through channels loaded (can be run without trunking or scanning enabled)
  if ( (opts->use_rigctl == 1 || opts->audio_in_type == 3) && c == 76) //Capital L key - Cycle Channels Forward
  {
    if (opts->analog_only == 1 && state->lcn_freq_count > 0)
    {
      scanner_skip_next (opts, state);
    }
    else
    {

    //extra safeguards due to sync issues with NXDN
    memset (state->nxdn_sacch_frame_segment, 1, sizeof(state->nxdn_sacch_frame_segment));
    memset (state->nxdn_sacch_frame_segcrc, 1, sizeof(state->nxdn_sacch_frame_segcrc));

    dmr_active_channel_clear (state);
    dmr_known_channels_clear (state);

    //reset dmr blocks
    dmr_reset_blocks (opts, state);

    //zero out additional items
    state->lasttg = 0;
    state->lasttgR = 0;
    state->lastsrc = 0;
    state->lastsrcR = 0;
    state->dmr_bcast_tg[0] = state->dmr_bcast_tg[1] = 0;
    state->dmr_hangtime[0] = state->dmr_hangtime[1] = 0;
    state->dmr_egps_time = 0;
    state->dmr_egps_slot_time[0] = 0;
    state->dmr_egps_slot_time[1] = 0;
    state->dmr_egps_flags = 0;
    state->dmr_egps_flags_time = 0;
    state->dmr_so = 0;
    state->dmr_soR = 0;
    state->dmr_fid = 0;
    state->dmr_fidR = 0;
    sprintf (state->call_string[0], "%s", "                     "); //21 spaces
    sprintf (state->call_string[1], "%s", "                     "); //21 spaces
    state->payload_algid = 0;
    state->payload_algidR = 0;
    state->payload_keyid = 0;
    state->payload_keyidR = 0;
    state->payload_mi = 0;
    state->payload_miR = 0;
    state->payload_miP = 0;
    state->payload_miN = 0;
    opts->p25_is_tuned = 0;
    state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
    state->gi[0] = -1;
    state->gi[1] = -1;

    //just copy and pasted the cycle logic for CC/signal hunting on no sync
    if (state->lcn_freq_roll >= state->lcn_freq_count) //fixed this to skip the extra wait out at the end of the list
    {
      state->lcn_freq_roll = 0; //reset to zero
    }

    //roll an extra value up if the current is the same as what's already loaded -- faster hunting on Cap+, etc
    if (state->lcn_freq_roll != 0)
    {
      if (state->trunk_lcn_freq[state->lcn_freq_roll-1] == state->trunk_lcn_freq[state->lcn_freq_roll])
      {
        state->lcn_freq_roll++;
        //check roll again if greater than expected, then go back to zero
        if (state->lcn_freq_roll >= state->lcn_freq_count)
        {
          state->lcn_freq_roll = 0; //reset to zero
        }
      }
    }

    //check that we have a non zero value first, then tune next frequency
    if (state->trunk_lcn_freq[state->lcn_freq_roll] != 0)
    {
      //rigctl
      if (opts->use_rigctl == 1)
      {
        if (opts->setmod_bw != 0 )  SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
        SetFreq(opts->rigctl_sockfd, state->trunk_lcn_freq[state->lcn_freq_roll]);
      }
      //rtl
      if (opts->audio_in_type == 3)
      {
        #ifdef USE_RTLSDR
        rtl_dev_tune (opts, state->trunk_lcn_freq[state->lcn_freq_roll]);
        #endif
      }

      fprintf (stderr, "\n User Activated Channel Cycle;");
      fprintf (stderr, "  Tuning to Frequency: %.06lf MHz\n",
                (double)state->trunk_lcn_freq[state->lcn_freq_roll]/1000000);

    }
    state->lcn_freq_roll++;
    state->last_cc_sync_time = time(NULL);


    //may need to test to see if we want to do the conditional below or not for symbol rate flipping

    //if P25p2 VCH and going back to P25p1 CC, flip symbolrate
    if (opts->frame_tetra == 1) { tetra_release_voice_slot(opts, state, 1); tetra_reset_state(state); }
    if (state->p25_cc_is_tdma == 0 && (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1))
    {
      state->samplesPerSymbol = 10;
      state->symbolCenter = 4;
    }

    //if P25p1 Data Revert on P25p2 TDMA CC, flip symbolrate
    if (state->p25_cc_is_tdma == 1 && (opts->frame_p25p1 == 1 || opts->frame_p25p2 == 1))
    {
      state->samplesPerSymbol = 8;
      state->symbolCenter = 3;
    }

    }
  }

  if (c == 118 && opts->audio_in_type == 3) //'v' key, cycle rtl volume multiplier, when active
  {
    if (opts->rtl_volume_multiplier == 1 || opts->rtl_volume_multiplier == 2) opts->rtl_volume_multiplier++;
    else opts->rtl_volume_multiplier = 1;
  }

  if (c == 86) // 'V' Key, toggle LPF
  {
    if (opts->use_lpf == 0) opts->use_lpf = 1;
    else opts->use_lpf = 0;
  }

  if (c == 66) // 'B' Key, toggle HPF
  {
    if (opts->use_hpf == 0) opts->use_hpf = 1;
    else opts->use_hpf = 0;
  }

  if (c == 78) // 'N' Key, toggle PBF
  {
    if (opts->use_pbf == 0) opts->use_pbf = 1;
    else opts->use_pbf = 0;
  }

  if (c == 72) // 'H' Key, toggle HPF on digital
  {
    if (opts->use_hpf_d == 0) opts->use_hpf_d = 1;
    else opts->use_hpf_d = 0;
  }

  if(opts->frame_provoice == 1 && c == 65) //'A' Key, toggle ESK mask 0xA0
  {
    if (state->esk_mask == 0) state->esk_mask = 0xA0;
    else state->esk_mask = 0;
  }
  else if (opts->audio_in_type == 3 && c == 65) //'A' Key, toggle AFC on RTL/rtl_tcp/SpyServer
  {
    #ifdef USE_RTLSDR
    rtl_set_afc_enabled(!rtl_get_afc_enabled());
    #endif
  }

  if(opts->frame_provoice == 1 && c == 83) //'S' Key, toggle STD or EA mode and reset
  {
    if (state->ea_mode == -1) state->ea_mode = 0;
    else if (state->ea_mode == 0) state->ea_mode = 1;
    else state->ea_mode = 0;

    //reset -- test to make sure these don't do weird things when reset
    state->edacs_site_id = 0;
    state->edacs_lcn_count = 0;
    state->edacs_cc_lcn = 0;
    state->edacs_vc_lcn = 0;
    state->edacs_tuned_lcn = -1;
    state->edacs_vc_call_type = 0;
    state->p25_cc_freq = 0;
    opts->p25_is_tuned = 0;
    state->lasttg = 0;
    state->lastsrc = 0;

  }

  //RTL PPM Manual Adjustment
  if (c == 125)
    opts->rtlsdr_ppm_error++;

  if (c == 123)
    opts->rtlsdr_ppm_error--;

  //RTL Gain Manual Adjustment
  if (c == 103)
  {
    if (opts->spyserver_enabled == 1)
    {
      #ifdef USE_RTLSDR
      if (spyserver_can_control() && opts->rtl_gain_value > 0)
      {
        opts->rtl_gain_value--;
      }
      #endif
    }
    else if (opts->rtl_gain_value > 0)
    {
      opts->rtl_gain_value--;
      opts->rtl_gain_actual = 0;
    }
  }

  if (c == 71)
  {
    if (opts->spyserver_enabled == 1)
    {
      #ifdef USE_RTLSDR
      int max_gain = spyserver_get_max_gain();
      if (spyserver_can_control() && opts->rtl_gain_value < max_gain)
      {
        opts->rtl_gain_value++;
      }
      #endif
    }
    else if (opts->rtl_gain_value < 49)
    {
      opts->rtl_gain_value++;
      opts->rtl_gain_actual = 0;
    }
  }
    

  //anything with an entry box will need the inputs and outputs stopped first
  //so probably just write a function to handle c input, and when c = certain values
  //needing an entry box, then stop all of those

  return 0;

} //end ncursesPrinter