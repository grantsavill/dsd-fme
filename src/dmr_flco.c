/*-------------------------------------------------------------------------------
 * dmr_flco.c
 * DMR Full Link Control, Short Link Control, TACT/CACH and related funtions
 *
 * Portions of link control/voice burst/vlc/tlc from LouisErigHerve
 * Source: https://github.com/LouisErigHerve/dsd/blob/master/src/dmr_sync.c
 *
 * LWVMOBILE
 * 2022-12 DSD-FME Florida Man Edition
 *-----------------------------------------------------------------------------*/

#include "dsd.h"

//combined flco handler (vlc, tlc, emb), minus the superfluous structs and strings
void dmr_flco (dsd_opts * opts, dsd_state * state, uint8_t lc_bits[], uint32_t CRCCorrect, uint32_t * IrrecoverableErrors, uint8_t type)
{

  //force slot to 0 if using dmr mono handling
  if (opts->dmr_mono == 1) state->currentslot = 0;

  uint8_t pf = 0;
  uint8_t reserved = 0;
  uint8_t flco = 0;
  uint8_t fid = 0;
  uint8_t so = 0;
  uint32_t target = 0;
  uint32_t source = 0;
  uint8_t capsite = 0;
  int restchannel = -1;
  int is_cap_plus = 0;
  int is_alias = 0;
  int is_gps = 0;
  UNUSED(capsite);
  int is_ras = 0;

  //XPT 'Things'
  int is_xpt = 0;
  uint8_t xpt_hand = 0;  //handshake
  uint8_t xpt_free = 0;  //free repeater
  uint8_t xpt_int  = 0;  //xpt channel to interrupt (channel/repeater call should occur on?)
  uint8_t xpt_res_a = 0; //unknown values of other bits of the XPT LC
  uint8_t xpt_res_b = 0; //unknown values of other bits of the XPT LC
  uint8_t xpt_res_c = 0; //unknown values of other bits of the XPT LC
  uint8_t target_hash[24]; //for XPT (and others if desired, get the hash and compare against SLC or XPT Status CSBKs)
  uint8_t tg_hash = 0; //value of the hashed TG
  UNUSED3(xpt_res_a, xpt_res_b, xpt_res_c);

  uint8_t slot = state->currentslot;
  uint8_t unk = 0; //flag for unknown FLCO + FID combo

  pf = (uint8_t)(lc_bits[0]); //Protect Flag -- Hytera XPT uses this to signify which TS the PDU is on
  reserved = (uint8_t)(lc_bits[1]); //Reserved -- Hytera XPT G/I bit; 0 - Individual; 1 - Group;
  flco = (uint8_t)ConvertBitIntoBytes(&lc_bits[2], 6); //Full Link Control Opcode
  fid = (uint8_t)ConvertBitIntoBytes(&lc_bits[8], 8); //Feature set ID (FID)
  so = (uint8_t)ConvertBitIntoBytes(&lc_bits[16], 8); //Service Options
  target = (uint32_t)ConvertBitIntoBytes(&lc_bits[24], 24); //Target or Talk Group
  source = (uint32_t)ConvertBitIntoBytes(&lc_bits[48], 24);

  //Kenwood w/ Scrambler Application on DMR
  uint8_t is_kenwood_sc = 0;
  if (*IrrecoverableErrors == 0 && CRCCorrect == 1 && pf == 1 && fid == 0x20 && (so & 0x40) == 0x40)
  {
    pf = 0; //turn off PF flag
    fid = 0; //Set to normal FID for Group or Private Call Decoding

    is_kenwood_sc = 1;
    if (type != 3)
      state->dmr_mfid = 0x20;

    //if forcing a keystream, flip the encryption bit for this to unmute
    if (state->ken_sc == 1)
      so ^= 0x40;
    else
    {
      if (slot == 0)
        state->payload_algid = 0x20;
      else state->payload_algidR = 0x20;
    }
  }

  //Kirisun
  if (*IrrecoverableErrors == 0 && CRCCorrect == 1 && fid == 0x0A) //&& (so & 0x40) == 0x40
  {
    //disable late entry for DMRA, Flag 3 if encrypted, 0 if not
    if (so & 0x40)
      opts->dmr_le = 3;
    else opts->dmr_le = 0;
  }

  //Hytera OTA Check Enabled, Set SRC from VLC (TLC and ELC differ)
  //NOTE: VLC will always be same for each radio if its a group call
  //while this is not the true src, it should be unique and static
  //TGT will also be random between calls in each VLC, so assign hard value
  if (state->hota_enc_check)
  {
    uint32_t t_target = 8686868;
    if (type == 1)
    {
      if (slot == 0)
      {
        state->lastsrc = source;
        state->lasttg = t_target;
      }
      else
      {
        state->lastsrcR = source;
        state->lasttgR = t_target;
      }

      fprintf (stderr, "\n%s", KYEL);
      fprintf (stderr, " SLOT %d ", slot+1);
      {
        const dsd_opts * fmt_opts = (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 || strcmp(state->dmr_branding_sub, "XPT ") == 0 || state->dmr_rest_channel > 0) ? NULL : opts;
        char tgt_s[16], src_s[16];
        fprintf(stderr, "TGT=%s SRC=%s ",
                dmr_format_id(fmt_opts, t_target, tgt_s, sizeof(tgt_s), 0),
                dmr_format_id(fmt_opts, source, src_s, sizeof(src_s), 0));
      }
      fprintf (stderr, "Encrypted Pseudo Call Information");
      fprintf (stderr, "%s", KNRM);

      return;
    }
    else if (type == 2)
    {
      fprintf (stderr, "\n%s", KRED);
      fprintf (stderr, " SLOT %d", slot+1);
      fprintf (stderr, " TLC Encrypted;");
      fprintf (stderr, "%s", KNRM);
      return;
    }
    else if (type == 3)
    {
      fprintf (stderr, "%s", KRED);
      fprintf (stderr, " SLOT %d", slot+1);
      fprintf (stderr, " EMB LC Encrypted;");
      fprintf (stderr, "%s", KNRM);
      return;
    }
  }
  //HOTA CTX was not recovered, so dump that and return;
  else if (state->hota_key_loaded && state->hota_ctx_ok[slot] == 0 && type == 3)
  {
    fprintf (stderr, "%s", KRED);
    fprintf (stderr, " SLOT %d", slot+1);
    fprintf (stderr, " EMB LC Missing CTX; Encrypted;");
    fprintf (stderr, "%s", KNRM);
    return;
  }
  else if (state->hota_key_loaded && *IrrecoverableErrors != 0 && type != 3)
  {
    fprintf (stderr, "\n%s", KRED);
    fprintf (stderr, " SLOT %d", slot+1);
    fprintf (stderr, " BPTC Irrecoverable Errors; Encrypted;");
    fprintf (stderr, "%s", KNRM);
    return;
  }

  //read ahead a little to get this for the xpt flag
  if (*IrrecoverableErrors == 0 && CRCCorrect == 1 && flco == 0x09 && fid == 0x68)
  {
    if (type != 3)
      state->dmr_mfid = 0x68;
    if (state->dmr_t3_syscode != 0 || strncmp (state->dmr_branding_sub, "Cap+", 4) == 0 ||
        state->dmr_rest_channel != -1 || state->dmr_t3_known_chan_count > 0)
    {
      dmr_active_channel_clear (state);
      dmr_known_channels_clear (state);
      state->dmr_rest_channel = -1;
      state->dmr_t3_syscode = 0;
      state->dmr_neighbor_count = 0;
    }
    sprintf (state->dmr_branding, "%s", "Hytera");
    sprintf (state->dmr_branding_sub, "XPT ");
  }

  //bug fix for Hytera Enhanced link control (go by the checksum in the message)
  //a good checksum will set IrrecoverableErrors back to zero
  if (fid == 0x68 && flco == 0x02 && *IrrecoverableErrors == 0)
    *IrrecoverableErrors = 1;

  //look at the dmr_branding_sub for the XPT string
  //branding sub is set at CSBK(68-3A and 3B), SLCO 8, and here on 0x09
  if (strcmp (state->dmr_branding_sub, "XPT ") == 0) is_xpt = 1;

  //hytera XPT -- disable the pf flag, is used for TS value in some Hytera XPT PDUs
  if (is_xpt) pf = 0;

  //check protect flag
  if (pf == 1)
  {
    if (type == 1) fprintf (stderr, "%s \n", KRED);
    if (type == 2) fprintf (stderr, "%s \n", KRED);
    if (type == 3) fprintf (stderr, "%s", KRED);
    fprintf (stderr, " SLOT %d", state->currentslot+1);
    fprintf (stderr, " Protected LC ");
    goto END_FLCO;
  }

  //Null Embedded Message (ETSI TS 102 361-1 7.1.2): ignore so we don't clobber active call state
  if (type == 3 && flco == 0 && fid == 0 && so == 0 && target == 0 && source == 0)
  {
    goto END_FLCO;
  }

  if (*IrrecoverableErrors == 0 && CRCCorrect == 1)
  {

    if (slot == 0) state->dmr_flco = flco;
    else state->dmr_flcoR = flco;
    //only latch generic dmr_mfid from strongly-checked full LC (VLC/TLC), not noisy 5-bit CRC EMB bursts
    if (type != 3 && fid != 0 && pf == 0 && !is_kenwood_sc)
    {
      state->dmr_mfid = fid;
      dmr_cc_scan_on_mfid (opts, state, fid);
    }

    //debug output for potential RAS indicators on Moto Systems during EMB (0x2X and 0x1X indicators)
    //TODO: Either leave handling of link control as is, or rework entire file to handle all the exceptions
    //that have been added to it over the years.
    if ( (flco & 0x30) && (fid == 0x10) && (type == 3) )
    {
      is_ras = 1;
      UNUSED(is_ras);
      // flco &= 0xCF; //mask off the RAS bits
      //NOTE: Mask breaks below check on talker alias on RAS systems WIP: Fixing That
    }

    //FID 0x10 and FLCO 0x14, 0x15, 0x16 and 0x17 confirmed as Moto EMB Alias
    //Can probably assume FID 0x10 FLCO 0x18 is Moto EMB GPS -- to be tested
    if ( fid == 0x10 && (flco == 0x14 || flco == 0x15 || flco == 0x16 || flco == 0x17 || flco == 0x18) )
    {
      flco = flco - 0x10;
      fid = 0;
    }

    //Embedded Talker Alias Header Only (format and len storage)
    if ((fid == 0 || fid == 0x68) && type == 3 && flco == 0x04)
    {
      is_alias = 1;
      dmr_talker_alias_lc_header(opts, state, slot, lc_bits);
    }

    //Embedded Talker Alias Header (continuation) and Blocks
    if ( (fid == 0 || fid == 0x68) && type == 3 && flco > 0x04 && flco < 0x08)
    {
      is_alias = 1;
      dmr_talker_alias_lc_blocks(opts, state, slot, flco-5, lc_bits);
    }

    //Embedded GPS
    if ((fid == 0 || fid == 0x68) && type == 3 && flco == 0x08)
    {
      is_gps = 1;
      dmr_embedded_gps(opts, state, lc_bits);
    }

    //look for Cap+ on VLC, TLC, or EMB, then set source and/or rest channel appropriately
    if (fid == 0x10 && ((flco & 0x1F) == 0x04 || (flco & 0x1F) == 0x07 || (type == 2 && (flco & 0x1F) == 0x05)))
    {
      is_cap_plus = 1;
      capsite = (uint8_t)ConvertBitIntoBytes(&lc_bits[48], 3); //don't believe so
      restchannel = (int)ConvertBitIntoBytes(&lc_bits[51], 5); //
      source = (uint32_t)ConvertBitIntoBytes(&lc_bits[56], 16);
      if ((flco & 0x1F) == 0x04 && type != 2)
        state->gi[slot] = 0;
      else state->gi[slot] = 1;
    }

    //Unknown CapMax/Moto Things
    if (fid == 0x10 && (flco == 0x08 || flco == 0x09 || flco == 0x28 || flco == 0x29))
    {
      //NOTE: fid 0x10 and flco 0x08 (emb) produces a lot of 'zero' bytes
      //this has been observed to happen often on CapMax systems, so I believe it could be some CapMax 'thing'
      //Unknown Link Control - FLCO=0x08 FID=0x10 SVC=0xC1 or FLCO=0x08 FID=0x10 SVC=0xC0 <- probably no SVC bits in the lc
      //flco 0x28 has also been observed lately but the tg and src values don't match
      //flco 0x29 just observed, similar pattern to 0x08 listed above
      //another flco 0x10 does seem to match, so is probably capmax group call flco
      if (type == 1) fprintf (stderr, "%s \n", KCYN);
      if (type == 2) fprintf (stderr, "%s \n", KCYN);
      if (type == 3) fprintf (stderr, "%s", KCYN);
      fprintf (stderr, " SLOT %d", state->currentslot+1);
      fprintf (stderr, " Motorola");
      unk = 1;
      goto END_FLCO;
    }

    //7.1.1.1 Terminator Data Link Control PDU - ETSI TS 102 361-3 V1.2.1 (2013-07)
    if (type == 2 && flco == 0x30)
    {
      fprintf (stderr, "%s \n", KRED);
      fprintf (stderr, " SLOT %d", state->currentslot+1);
      fprintf (stderr, " Data Terminator (TD_LC) ");
      fprintf (stderr, "%s", KNRM);

      //reset data header format storage
      state->data_header_format[slot] = 7;
      //reset data header sap storage
      state->data_header_sap[slot] = 0;
      //flag off data header validity
      state->data_header_valid[slot] = 0;
      //flag off conf data flag
      state->data_conf_data[slot] = 0;
      //reset padding
      state->data_block_poc[slot] = 0;
      //reset byte counter
      state->data_byte_ctr[slot] = 0;
      //reset ks start value
      state->data_ks_start[slot] = 0;
      //reset talker alias so a stale voice alias does not prefix data/LRRP info on TD_LC
      dmr_talker_alias_reset(state, slot);

      goto END_FLCO;
    }

    //Tait Talker Alias
    if (fid == 0x58 && flco == 0x08 && type == 3)
    {
      fprintf (stderr, "%s", KCYN);
      fprintf (stderr, " SLOT %d", state->currentslot+1);
      fprintf (stderr, " Tait Talker Alias: ");
      char tta_str[8]; memset(tta_str, 0, sizeof(tta_str));
      for (int i = 0; i < 7; i++)
        tta_str[i] = (uint8_t)ConvertBitIntoBytes(&lc_bits[16+(i*8)], 8);
      if (tta_str[0] >= 0x20 && tta_str[0] < 0x7F)
      {
        state->dmr_mfid = 0x58;
        dmr_cc_scan_on_mfid (opts, state, 0x58);
      }
      fprintf (stderr, "%s", tta_str);
      uint32_t source = 0;
      if (slot == 0)
        source = state->lastsrc;
      else source = state->lastsrcR;

      if (state->event_history_s[slot].Event_History_Items[0].source_id == source)
        sprintf (state->event_history_s[slot].Event_History_Items[0].alias, "%s; ", tta_str);
      sprintf (state->generic_talker_alias[slot], "Talker Alias: %s; ", tta_str);

      goto END_FLCO;
    }
    //Unknown Tait Things
    else if (fid == 0x58)
    {
      //NOTE: fid 0x58 (tait) had a single flco 0x06 emb observed, but without the other blocks (4,5,7) for an alias
      //will need to observe this one, or just remove it from the list, going to isolate tait lc for now
      if (type == 1) fprintf (stderr, "%s \n", KCYN);
      if (type == 2) fprintf (stderr, "%s \n", KCYN);
      if (type == 3) fprintf (stderr, "%s", KCYN);
      fprintf (stderr, " SLOT %d", state->currentslot+1);
      fprintf (stderr, " Tait");
      unk = 1;
      goto END_FLCO;
    }

    //look for any Hytera XPT system, adjust TG to 16-bit allocation
    //Groups use only 8 out of 16, but 16 always seems to be allocated
    //private calls use 16-bit target values hashed to 8-bit in the site status csbk
    //the TLC preceeds the VLC for a 'handshake' call setup in XPT

    //truncate if XPT is set
    if (is_xpt == 1)
    {
      target = (uint32_t)ConvertBitIntoBytes(&lc_bits[32], 16); //16-bit allocation
      source = (uint32_t)ConvertBitIntoBytes(&lc_bits[56], 16); //16-bit allocation

      //the crc8 hash is the value represented in the CSBK when dealing with private calls
      for (int i = 0; i < 16; i++) target_hash[i] = lc_bits[32+i];
      tg_hash = crc8 (target_hash, 16);
    }

    //XPT Call 'Grant/Alert' Setup Occurs in TLC with a flco 0x09
    if (fid == 0x68 && flco == 0x09)
    {
      //The CSBK always uses an 8-bit TG/TGT; The White Papers (user manuals) say 8-bit TG and 16-bit SRC addressing
      //private calls and indiv data calls use a hash of their 8 bit tgt values in the CSBK
      xpt_int = (uint8_t)ConvertBitIntoBytes(&lc_bits[16], 4); //This is consistent with an LCN value, not an LSN value
      xpt_free = (uint8_t)ConvertBitIntoBytes(&lc_bits[24], 4); //24 and 4 on 0x09
      xpt_hand = (uint8_t)ConvertBitIntoBytes(&lc_bits[28], 4); //handshake kind: 0 - ordinary; 1-2 Interrupts; 3-15 reserved;

      target = (uint32_t)ConvertBitIntoBytes(&lc_bits[32], 16); //16-bit allocation
      source = (uint32_t)ConvertBitIntoBytes(&lc_bits[56], 16); //16-bit allocation

      //the bits that are left behind
      xpt_res_a = (uint8_t)ConvertBitIntoBytes(&lc_bits[20], 4); //after the xpt_int channel, before the free repeater channel -- call being established = 7; call connected = 0; ??
      xpt_res_b = (uint8_t)ConvertBitIntoBytes(&lc_bits[48], 8); //where the first 8 bits of the SRC would be

      //the crc8 hash is the value represented in the CSBK when dealing with private calls
      for (int i = 0; i < 16; i++) target_hash[i] = lc_bits[32+i];
      tg_hash = crc8 (target_hash, 16);

      fprintf (stderr, "%s \n", KGRN);
      fprintf (stderr, " SLOT %d ", state->currentslot+1);
      if (opts->payload == 1) fprintf(stderr, "FLCO=0x%02X FID=0x%02X ", flco, fid);
      fprintf (stderr, "TGT=%u SRC=%u ", target, source);

      fprintf (stderr, "Hytera XPT ");

      //Group ID ranges from 1 to 240; emergency group call ID ranges from 250 to 254; all call ID is 255.
      if (reserved == 1)
      {
        fprintf (stderr, "Group "); //according to observation
        if (target > 248 && target < 255) fprintf (stderr, "Emergency ");
        if (target == 255) fprintf (stderr, "All ");
      }
      else fprintf (stderr, "Private "); //according to observation
      fprintf (stderr, "Call Alert "); //Alert or Grant

      //reorganized all the 'extra' data to a second line and added extra verbosity
      if (opts->payload == 1) fprintf (stderr, "\n  ");
      if (opts->payload == 1) fprintf (stderr, "%s", KYEL);
      //only display the hashed tgt value if its a private call and not a group call
      if (reserved == 0 && opts->payload == 1) fprintf(stderr, "TGT Hash=%d; ", tg_hash);
      if (opts->payload == 1) fprintf(stderr, "HSK=%X; ", xpt_hand);
      //extra verbosity on handshake types found in the patent
      if (opts->payload == 1)
      {
        fprintf (stderr, "Handshake - ");
        if (xpt_hand == 0) fprintf (stderr, "Ordinary; ");
        else if (xpt_hand == 1) fprintf (stderr, "Callback/Alarm Interrupt; ");
        else if (xpt_hand == 2) fprintf (stderr, "Release Channel Interrupt; ");
        else fprintf (stderr, "Reserved; ");
      }

      // if (opts->payload == 1)
      // {
      //   if (xpt_res_a == 0) fprintf (stderr, "Call Connected; ");
      //   if (xpt_res_a == 1) fprintf (stderr, "Data Call Request; ");
      //   if (xpt_res_a == 7) fprintf (stderr, "Voice Call Request; ");
      //   if (xpt_res_a == 2) fprintf (stderr, "Unknown Status; ");
      // }

      //logical repeater channel, not the logical slot value in the CSBK
      if (opts->payload == 1) fprintf(stderr, "Call on LCN %d; ", xpt_int); //LCN channel call or 'interrupt' will occur on
      // if (opts->payload == 1) fprintf(stderr, "RS A[%01X]B[%02X]C[%02X]; ", xpt_res_a, xpt_res_b, xpt_res_c); //leftover bits
      if (opts->payload == 1) fprintf (stderr, "Free LCN %d; ", xpt_free); //current free repeater LCN channel
      fprintf (stderr, "%s ", KNRM);

      //add string for ncurses terminal display
      state->dmr_xpt_free_lcn = (xpt_free >= 1 && xpt_free <= 8) ? (int)xpt_free : -1;
      if (xpt_free >= 1 && xpt_free <= 8)
        dmr_cap_record_known_lsn (state, (int)xpt_free * 2 - 1);
      if (xpt_int >= 1 && xpt_int <= 8)
        dmr_cap_record_known_lsn (state, (int)xpt_int * 2 - 1);
      state->dmr_site_parms[0] = '\0';

      is_xpt = 1;
      dmr_lcn_finder_on_xpt_call_alert (opts, state, slot, xpt_int, xpt_free, xpt_hand,
                                        (reserved == 1) ? 1 : 0, target, source);
      goto END_FLCO;
    }

    //Hytera XPT 'Others' -- moved the patent opcodes here as well for now
    if ( fid == 0x68 && (flco == 0x13 || flco == 0x31 || flco == 0x2E || flco == 0x2F) )
    {
      if (type == 1) fprintf (stderr, "%s \n", KCYN);
      if (type == 2) fprintf (stderr, "%s \n", KCYN);
      if (type == 3) fprintf (stderr, "%s", KCYN);
      fprintf (stderr, " SLOT %d", state->currentslot+1);
      fprintf (stderr, " Hytera ");
      unk = 1;
      goto END_FLCO;
    }

    //unknown other manufacturer or OTA ENC, etc.
    //removed tait from the list, added hytera 0x08, added Kirisun and KW Scrambler LC
    if (fid != 0 && fid != 0x68 && fid != 0x10 && fid != 0x08 && fid != 0x0A && is_kenwood_sc == 0)
    {
      if (type == 1) fprintf (stderr, "%s \n", KYEL);
      if (type == 2) fprintf (stderr, "%s \n", KYEL);
      if (type == 3) fprintf (stderr, "%s", KYEL);
      fprintf (stderr, " SLOT %d", state->currentslot+1);
      fprintf (stderr, " Unknown LC ");
      unk = 1;
      goto END_FLCO;
    }

  }
  else //Look for Hytera PI LC (this may fail the FEC, but have a secondary checksum value)
  {
    if (fid == 0x68 && flco == 0x02)
    {
      uint8_t checksum = 0;
      uint8_t alg = (uint8_t)ConvertBitIntoBytes(&lc_bits[0], 8);
      uint8_t key = (uint8_t)ConvertBitIntoBytes(&lc_bits[16], 8);
      unsigned long long int mi = (unsigned long long int)ConvertBitIntoBytes(&lc_bits[24], 40);
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, " Slot %d Alg: %02X; KEY ID: %02X; MI(40): %010llX;", slot+1, alg, key, mi);
      fprintf (stderr, " Hytera Enhanced; ");

      if (slot == 0 && state->R != 0)
        fprintf (stderr, "Key: %010llX; ", state->R);

      if (slot == 1 && state->RR != 0)
        fprintf (stderr, "Key: %010llX; ", state->RR);

      for (int i = 0; i < 8; i++)
      {
        checksum += (uint8_t)ConvertBitIntoBytes(&lc_bits[i*8], 8);
        checksum &= 0xFF;
      }
      checksum = ~checksum & 0xFF;
      checksum++;

      //debug
      // fprintf (stderr, " CHKSUM: %02X / %02X", checksum, (uint8_t)ConvertBitIntoBytes(&lc_bits[64], 8));

      if (checksum == (uint8_t)ConvertBitIntoBytes(&lc_bits[64], 8))
      {
        if (slot == 0)
        {
          state->dmr_so |= 0x8040; //OR the enc bit onto the SO
          state->payload_algid = alg;
          state->payload_keyid = key;
          state->payload_mi = mi;
        }
        else
        {
          state->dmr_soR |= 0x8040; //OR the enc bit onto the SO
          state->payload_algidR = alg;
          state->payload_keyidR = key;
          state->payload_miR = mi;
        }

        //disable late entry for DMRA (hopefully, there aren't any systems running both DMRA and Hytera Enhanced mixed together)
        opts->dmr_le = 2;

        *IrrecoverableErrors = 0; //only set if checksum passes
      }

      if (checksum == (uint8_t)ConvertBitIntoBytes(&lc_bits[64], 8))
        // fprintf (stderr, " (Checksum Okay);");
        {;}
      else
      {
        fprintf (stderr, "%s", KRED);
        fprintf (stderr, " (Checksum Err);");
        fprintf (stderr, "\n");
      }

      fprintf (stderr, "%s ", KNRM);
      goto END_FLCO;
    }
  }

  if(*IrrecoverableErrors == 0 && CRCCorrect == 1 && is_alias == 0 && is_gps == 0)
  {
    unsigned int prev_so = (slot == 0) ? state->dmr_so : state->dmr_soR;
    uint32_t prev_tg     = (slot == 0) ? (uint32_t)state->lasttg : (uint32_t)state->lasttgR;
    uint32_t prev_src    = (slot == 0) ? (uint32_t)state->lastsrc : (uint32_t)state->lastsrcR;
    if (type != 1 && target != 0 && source != 0 &&
        ((target == prev_tg && source == prev_src) || (type == 2 && target == prev_src && source == prev_tg)))
      so |= (uint8_t)(prev_so & 0x0C);

    if (flco == 0x00 && target != 0 && state->dmr_bcast_tg[slot] == target)
      so |= 0x08;
    else if (target != 0 && state->dmr_bcast_tg[slot] != 0 && state->dmr_bcast_tg[slot] != target)
      state->dmr_bcast_tg[slot] = 0;

    if (fid != 0x68 && ((flco & 0x1F) == 0x4 || (flco & 0x1F) == 0x5 || (flco & 0x1F) == 0x7))
      state->gi[slot] = ((flco & 0x1F) == 0x4 && type != 2) ? 0 : 1;
    else if (flco == 0x3 || flco == 0x13 || flco == 0x23)
      state->gi[slot] = 1;
    else
      state->gi[slot] = 0;

    if (type != 2) //VLC and EMB, set our target, source, so, and fid per channel
    {
      if (state->currentslot == 0)
      {
        state->data_header_valid[0] = 0;
        if (type == 1) state->dmr_hangtime[0] = 0;
        if (type == 1 || (state->lasttg != 0 && target != (uint32_t)state->lasttg) ||
            (state->lastsrc != 0 && source != (uint32_t)state->lastsrc))
          ambe_hw_reset_call(0);
        if ((so & 0x40) == 0)
          state->payload_algid = state->payload_mi = state->payload_miP = state->payload_keyid = 0;
        state->dmr_fid = fid;
        state->dmr_so = so | 0x8000;
        state->lasttg = target;
        state->lastsrc = source;
        //talker change: drop old alias pieces
        dmr_talker_alias_sync_source (state, 0, source);
      }
      if (state->currentslot == 1)
      {
        state->data_header_valid[1] = 0;
        if (type == 1) state->dmr_hangtime[1] = 0;
        if (type == 1 || (state->lasttgR != 0 && target != (uint32_t)state->lasttgR) ||
            (state->lastsrcR != 0 && source != (uint32_t)state->lastsrcR))
          ambe_hw_reset_call(1);
        if ((so & 0x40) == 0)
          state->payload_algidR = state->payload_miR = state->payload_miN = state->payload_keyidR = 0;
        state->dmr_fidR = fid;
        state->dmr_soR = so | 0x8000;
        state->lasttgR = target;
        state->lastsrcR = source;
        //talker change: drop old alias pieces
        dmr_talker_alias_sync_source (state, 1, source);
      }

      //update cc amd vc sync time for trunking purposes (particularly Con+)
      if (!trunk_is_dmr_slot_blocked(opts, state, state->currentslot))
        state->last_vc_sync_time = time(NULL);
      state->last_cc_sync_time = time(NULL);

    }

    if (type == 2) //TLC, update so and zero fid, crypto, and PDU state per channel (keep lasttg/lastsrc, dmr_so, and Talker Alias until IDLE / carrier drop)
    {
      if (prev_tg == 0 && prev_src == 0 && target != 0 && source != 0)
      {
        SNDFILE * slot_wav = (slot == 0) ? opts->wav_out_f : opts->wav_out_fR;
        int has_unlabelled_voice = (opts->dmr_stereo_wav == 1 && opts->static_wav_file == 0 &&
                                    slot_wav != NULL && sf_seek(slot_wav, 0, SEEK_CUR) > 0);
        int had_vc = (slot == 0) ? (state->DMRvcL > 0) : (state->DMRvcR > 0);
        if (has_unlabelled_voice || had_vc)
        {
          if (slot == 0)
          {
            state->lasttg = target;
            state->lastsrc = source;
          }
          else
          {
            state->lasttgR = target;
            state->lastsrcR = source;
          }
          prev_tg = target;
          prev_src = source;
        }
      }

      if (state->currentslot == 0)
      {
        state->errs = 0;
        state->errs2 = 0;
        state->dmr_fid = 0;
        state->dmr_so = (prev_tg != 0 || prev_src != 0 || state->dmr_hangtime[0]) ? (so | 0x8000) : 0;
        state->payload_algid = 0;
        state->payload_mi = 0;
        state->payload_miP = 0;
        state->payload_keyid = 0;
        state->dropL = 256;
        state->DMRvcL = 0;
        ambe_hw_reset_slot(0);
        //reset gain
        if (opts->floating_point == 1)
          state->aout_gain = opts->audio_gain;

        // sprintf (state->event_history_s[0].Event_History_Items[0].alias, "%s", "BUMBLEBEETUNA");
        memset (state->dmr_pdu_sf[0], 0, sizeof(state->dmr_pdu_sf[0]));

        //Hytera OTA Encryption
        memset(state->hota_lc_ctx[0], 0, sizeof(state->hota_lc_ctx[0]));
        state->hota_ctx_ok[0] = 0;
        state->hota_sbrc_idx1[0] = -1;
        state->hota_sbrc_idx2[0] = -1;
      }
      if (state->currentslot == 1)
      {
        state->errsR = 0;
        state->errs2R = 0;
        state->dmr_fidR = 0;
        state->dmr_soR = (prev_tg != 0 || prev_src != 0 || state->dmr_hangtime[1]) ? (so | 0x8000) : 0;
        state->payload_algidR = 0;
        state->payload_miR = 0;
        state->payload_miN = 0;
        state->payload_keyidR = 0;
        state->dropR = 256;
        state->DMRvcR = 0;
        ambe_hw_reset_slot(1);
        //reset gain
        if (opts->floating_point == 1)
          state->aout_gainR = opts->audio_gain;

        // sprintf (state->event_history_s[1].Event_History_Items[0].alias, "%s", "BUMBLEBEETUNA");
        memset (state->dmr_pdu_sf[1], 0, sizeof(state->dmr_pdu_sf[1]));

        //Hytera OTA Encryption
        memset(state->hota_lc_ctx[1], 0, sizeof(state->hota_lc_ctx[1]));
        state->hota_ctx_ok[1] = 0;
        state->hota_sbrc_idx1[1] = -1;
        state->hota_sbrc_idx2[1] = -1;
      }

    }

    //only assign this value here if not trunking
    // if (opts->p25_trunk == 0) //may be safe to always do this now with code changes, will want to test at some point (tg hold w/ dual voice / slco may optimally need this set)
    {
      if (restchannel >= 1 && restchannel <= 16)
      {
        state->dmr_rest_channel = restchannel;
        dmr_cap_clear_lsn (state, restchannel);
        state->dmr_mfid = 0x10;
        sprintf (state->dmr_branding, "%s", "Motorola");
        sprintf (state->dmr_branding_sub, "%s", "Cap+ ");
        if (strncmp(state->dmr_site_parms, "Site ", 5) != 0)
          state->dmr_site_parms[0] = 0;
        if (state->trunk_chan_map[restchannel] != 0)
          state->p25_cc_freq = state->trunk_chan_map[restchannel];
        dmr_lcn_finder_on_cap_rest (opts, state, restchannel);
      }
    }

    dmr_lcn_finder_on_voice_lc (opts, state, slot, target, source,
                                (state->gi[slot] == 0) ? 1 : 0,
                                (type != 3) ? 1 : 0,
                                (uint8_t)is_cap_plus, restchannel);

    if (type == 1) fprintf (stderr, "%s \n", KGRN);
    if (type == 2) fprintf (stderr, "%s \n", KRED);
    if (type == 3) fprintf (stderr, "%s", KGRN);

    fprintf (stderr, " SLOT %d ", state->currentslot+1);
    {
      const dsd_opts * fmt_opts = (is_cap_plus || is_xpt || strcmp(state->dmr_branding_sub, "Cap+ ") == 0 || strcmp(state->dmr_branding_sub, "XPT ") == 0 || state->dmr_rest_channel > 0) ? NULL : opts;
      char tgt_s[16], src_s[16];
      fprintf(stderr, "TGT=%s SRC=%s ",
              dmr_format_id(fmt_opts, target, tgt_s, sizeof(tgt_s), 0),
              dmr_format_id(fmt_opts, source, src_s, sizeof(src_s), 0));
    }
    if (opts->payload == 1 && is_xpt == 1 && flco == 0x3) fprintf(stderr, "HASH=%d ", tg_hash);
    if (opts->payload == 1) fprintf(stderr, "FLCO=0x%02X FID=0x%02X SVC=0x%02X ", flco, fid, so);

    //0x04 and 0x05 on a TLC indicate a Cap+ Private Call Terminator
    //0x04 on a VLC seems to indicate a Cap+ Group Call Header   <--single bit flip from normal group
    //0x07 on a VLC seems to indicate a Cap+ Private Call Header <--single bit flip from normal private
    //0x20 on the Embedded Voice Burst Sync seems to indicate a Moto w/ FID 0x10   Group Call in progress (RAS)
    //0x23 on the Embedded Voice Burst Sync seems to indicate a Moto w/ FID 0x10 Private Call in progress (RAS)

    const char * kind = NULL;
    const char * mod = "";
    if (fid == 0x68) kind = "Hytera";

    else if ((flco & 0x1F) == 0x4 || (flco & 0x1F) == 0x5 || (flco & 0x1F) == 0x7) //Cap+ Things (double check 0x05)
    {
      // sprintf (state->call_string[slot], " Cap+");
      fprintf (stderr, "Cap+ ");
      if ((flco & 0x1F) == 0x4 && type != 2)
      {
        kind = "Group";
        fprintf (stderr, "Group ");
        state->gi[slot] = 0;
      }
      else
      {
        kind = "Private";
        fprintf (stderr, "Private ");
        state->gi[slot] = 1;
      }
    }
    else if (flco == 0x3 || flco == 0x13 || flco == 0x23) //UU_V_Ch_Usr
    {
      kind = "Private";
      fprintf (stderr, "Private ");
      state->gi[slot] = 1;
    }
    else //Grp_V_Ch_Usr
    {
      kind = "Group";
      fprintf (stderr, "Group ");
      state->gi[slot] = 0;
    }

    if(so & 0x80)
    {
      mod = "Emergency";
      fprintf (stderr, "%s", KRED);
      fprintf(stderr, "Emergency ");
    }
    else if ((so & 0x40) && (so & 0x08))
      mod = "Enc Bcast";
    else if (so & 0x40)
      mod = "Encrypted";
    else if (so & 0x08)
      mod = "Broadcast";
    else if (so & 0x04)
      mod = "OVCM";
    else if ((fid == 0x10) && (so & 0x20))
      mod = "TXI";
    else if ((so & 0x03) == 0x01)
      mod = "Priority 1";
    else if ((so & 0x03) == 0x02)
      mod = "Priority 2";
    else if ((so & 0x03) == 0x03)
      mod = "Priority 3";

    dsd_set_call_string (state, slot, kind, mod);

    if(so & 0x40)
    {
      //REMUS! Uncomment Line Below if desired
      // strcat (state->call_string[slot], " Encrypted");
      fprintf (stderr, "%s", KRED);
      fprintf(stderr, "Encrypted ");

      //experimental TG LO/B if ENC trunked following disabled //DMR -- LO Trunked Enc Calls WIP; #121
      if (opts->p25_trunk == 1 && !dmr_lcn_finder_blocks_trunking(opts) && opts->trunk_tune_enc_calls == 0 && state->gi[slot] != 1) //&& type != 2
      {
        int i, lo = 0;
        uint32_t t = 0; char gm[3]; char gn[100];

        //check to see if this group already exists, or has already been locked out, or is allowed
        for (i = 0; i <= state->group_tally; i++)
        {
          t = (uint32_t)state->group_array[i].groupNumber;
          if (target == t && t != 0)
          {
            lo = 1;
            //write current mode and name to temp strings
            sprintf (gm, "%s", state->group_array[i].groupMode);
            sprintf (gn, "%s", state->group_array[i].groupName);
            break;
          }
        }

        //if group doesn't exist, or isn't locked out, then do so now.
        if (lo == 0)
        { //changing from DE to B to fit the rest of the lockout logic ("Buzzer Fix")
          state->group_array[state->group_tally].groupNumber = target;
          sprintf (state->group_array[state->group_tally].groupMode, "%s", "B");
          sprintf (state->group_array[state->group_tally].groupName, "%s", "ENC LO");
          sprintf (gm, "%s", "B");
          sprintf (gn, "%s", "ENC LO");
          state->group_tally++;
        }

        //run a watchdog here so we can update this with the crypto variables and ENC LO
        if (target != 0 && lo == 0)
        {
          const dsd_opts * fmt_opts = (is_cap_plus || is_xpt || strcmp(state->dmr_branding_sub, "Cap+ ") == 0 || strcmp(state->dmr_branding_sub, "XPT ") == 0 || state->dmr_rest_channel > 0) ? NULL : opts;
          char tgt_s[16];
          sprintf (state->event_history_s[slot].Event_History_Items[0].internal_str, "Target: %s has been locked out; Encryption Lock Out Enabled.",
                   dmr_format_id(fmt_opts, target, tgt_s, sizeof(tgt_s), 0));
          watchdog_event_current(opts, state, slot);
        }

      }

    }
    //REMUS! Uncomment Line Below if desired
    // else strcat (state->call_string[slot], "          ");


    if (1 == 1) //fid == 0x10
    {
      /* Check the "Service Option" bits */
      if( (fid == 0x10) && (so & 0x20) ) //Motorola FID 0x10 Only
      {
        //REMUS! Uncomment Line Below if desired
        // strcat (state->call_string[slot], " TXI");
        fprintf(stderr, "TXI ");
      }
      if ( (fid == 0x10) && (so & 0x10) ) //Motorola FID 0x10 Only
      {
        //REMUS! Uncomment Line Below if desired
        // strcat (state->call_string[slot], " RPT");
        fprintf(stderr, "RPT "); //Short way of saying the next SF's VC6 will be pre-empted/repeat frames for the TXI backwards channel
      }
      if(so & 0x08)
      {
        //REMUS! Uncomment Line Below if desired
        // strcat (state->call_string[slot], "-BC   ");
        fprintf(stderr, "Broadcast ");
      }
      if(so & 0x04)
      {
        //REMUS! Uncomment Line Below if desired
        // strcat (state->call_string[slot], "-OVCM ");
        fprintf(stderr, "OVCM ");
      }
      if(so & 0x03)
      {
        if((so & 0x03) == 0x01)
        {
          //REMUS! Uncomment Line Below if desired
          // strcat (state->call_string[slot], "-P1");
          fprintf(stderr, "Priority 1 ");
        }
        else if((so & 0x03) == 0x02)
        {
          //REMUS! Uncomment Line Below if desired
          // strcat (state->call_string[slot], "-P2");
          fprintf(stderr, "Priority 2 ");
        }
        else if((so & 0x03) == 0x03)
        {
          //REMUS! Uncomment Line Below if desired
          // strcat (state->call_string[slot], "-P3");
          fprintf(stderr, "Priority 3 ");
        }
        else /* We should never go here */
        {
          //REMUS! Uncomment Line Below if desired
          // strcat (state->call_string[slot], "  ");
          fprintf(stderr, "No Priority ");
        }
      }
    }

    //should rework this back into the upper portion
    if (fid == 0x0A) fprintf (stderr, "Kirisun ");
    if (fid == 0x68) fprintf (stderr, "Hytera ");
    if (is_xpt) fprintf (stderr, "XPT ");
    if (fid == 0x68 && flco == 0x00)
    {
      fprintf (stderr, "Group ");
      state->gi[slot] = 0;
    }
    if (fid == 0x68 && flco == 0x03)
    {
      fprintf (stderr, "Private ");
      state->gi[slot] = 1;
    }

    if (is_kenwood_sc)
      fprintf(stderr, "Kenwood Scrambler ");

    fprintf(stderr, "Call ");


    //check Cap+ rest channel info if available and good fec
    if (is_cap_plus == 1)
    {
      if (restchannel >= 1 && restchannel <= 16)
      {
        fprintf (stderr, "%s ", KYEL);
        fprintf (stderr, "Rest LSN: %d", restchannel);
      }
    }

    fprintf (stderr, "%s ", KNRM);

    //group labels
    if (state->gi[slot] != 1)
    {
      for (int i = 0; i < state->group_tally; i++)
      {
        //Remus! Change target to source if you prefer
        if (state->group_array[i].groupNumber == target)
        {
          fprintf (stderr, "%s", KCYN);
          fprintf (stderr, "[%s] ", state->group_array[i].groupName);
          fprintf (stderr, "%s", KNRM);
        }
      }
    }

    //BUGFIX: Include slot and algid so we don't accidentally print more than one loaded key
    //this can happen on Missing PI header and LE when the keyloader has loaded a TG/Hash key and an RC4 key simultandeously
    //subsequennt EMB would print two key values until call cleared out

    if (state->K != 0 && fid == 0x10 && so & 0x40 && slot == 0 && state->payload_algid == 0)
    {
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key %lld ", state->K);
      fprintf (stderr, "%s ", KNRM);
    }

    if (state->K != 0 && fid == 0x10 && so & 0x40 && slot == 1 && state->payload_algidR == 0)
    {
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key %lld ", state->K);
      fprintf (stderr, "%s ", KNRM);
    }

    if (state->K1 != 0 && fid == 0x68 && so & 0x40 && slot == 0 && state->payload_algid == 0)
    {
      if (state->K2 != 0) fprintf (stderr, "\n ");
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key %010llX ", state->K1);
      if (state->K2 != 0) fprintf (stderr, "%016llX ", state->K2);
      if (state->K4 != 0) fprintf (stderr, "%016llX %016llX", state->K3, state->K4);
      fprintf (stderr, "%s ", KNRM);
    }

    if (state->K1 != 0 && fid == 0x68 && so & 0x40 && slot == 1 && state->payload_algidR == 0)
    {
      if (state->K2 != 0) fprintf (stderr, "\n ");
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key %010llX ", state->K1);
      if (state->K2 != 0) fprintf (stderr, "%016llX ", state->K2);
      if (state->K4 != 0) fprintf (stderr, "%016llX %016llX", state->K3, state->K4);
      fprintf (stderr, "%s ", KNRM);
    }

    if (slot == 0 && state->payload_algid == 0x21 && state->R != 0)
    {
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key %010llX ", state->R);
      fprintf (stderr, "%s ", KNRM);
    }

    if (slot == 1 && state->payload_algidR == 0x21 && state->RR != 0)
    {
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key %010llX ", state->RR);
      fprintf (stderr, "%s ", KNRM);
    }

    if (slot == 0 && state->payload_algid == 0x02 && state->R != 0)
    {
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key: %010llX ", state->R);
      fprintf (stderr, "%s ", KNRM);
    }

    if (slot == 1 && state->payload_algidR == 0x02 && state->RR != 0)
    {
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key: %010llX ", state->RR);
      fprintf (stderr, "%s ", KNRM);
    }

    if (slot == 0 && (state->payload_algid == 0x25 || state->payload_algid == 0x24) && state->aes_key_loaded[0] == 1)
    {
      fprintf (stderr, "\n ");
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key: %016llX %016llX ", state->A1[0], state->A2[0]);
      if (state->payload_algid == 0x25)
        fprintf (stderr, "%016llX %016llX", state->A3[0], state->A4[0]);
      fprintf (stderr, "%s ", KNRM);
    }

    if (slot == 1 && (state->payload_algidR == 0x25 || state->payload_algidR == 0x24) && state->aes_key_loaded[1] == 1)
    {
      fprintf (stderr, "\n ");
      fprintf (stderr, "%s", KYEL);
      fprintf (stderr, "Key: %016llX %016llX ", state->A1[1], state->A2[1]);
      if (state->payload_algidR == 0x25)
        fprintf (stderr, "%016llX %016llX", state->A3[1], state->A4[1]);
      fprintf (stderr, "%s ", KNRM);
    }

    //Return to CC via synthetic P_CLEAR when trunking onto a locked-out call (ENC LO, PVT LO, GRP LO, or [B])
    if (opts->p25_trunk == 1 && !dmr_lcn_finder_blocks_trunking(opts) &&
        trunk_is_dmr_slot_blocked(opts, state, slot) &&
        (state->p25_cc_freq != 0 ||
         (state->lcn_freq_count > 1 && trunk_is_dmr_slot_blocked(opts, state, (slot ^ 1) & 1))))
    {
      long int cur_freq = trunk_get_current_freq(opts, state);
      if (state->p25_cc_freq == 0 ||
          (cur_freq != 0 && cur_freq != state->p25_cc_freq) ||
          (cur_freq == 0 && opts->p25_is_tuned == 1))
      {
        uint8_t dummy[12]; uint8_t dbits[96];
        memset (dummy, 0, sizeof(dummy));
        memset (dbits, 0, sizeof(dbits));
        dummy[0] = 46; dummy[1] = 255;
        dmr_cspdu (opts, state, dbits, dummy, 1, 0);
      }
      else if (opts->p25_is_tuned == 1)
      {
        int oslot = (slot ^ 1) & 1;
        uint8_t oburst = (oslot == 0) ? state->dmrburstL : state->dmrburstR;
        int oslot_blocked = trunk_is_dmr_slot_blocked(opts, state, oslot);
        if (oslot_blocked || (!state->dmr_hangtime[oslot] && oburst != 16 && oburst != 0 && oburst != 1 && oburst != 2))
        {
          opts->p25_is_tuned = 0;
          state->last_vc_sync_time = 0;
          state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
        }
      }
    }

  }

  END_FLCO:

  // Blank call_string on an orphaned TLC when no call is active on the slot
  if (type == 2 && slot < 2 && !state->dmr_hangtime[slot] &&
      ((slot == 0 && state->lasttg == 0 && state->lastsrc == 0) ||
       (slot == 1 && state->lasttgR == 0 && state->lastsrcR == 0)))
  {
    sprintf (state->call_string[slot], "%s", "                     ");
  }

  if (unk == 1 || pf == 1)
  {
    fprintf(stderr, " FLCO=0x%02X FID=0x%02X ", flco, fid);
    if (unk == 1)
    {
      fprintf (stderr, "Payload: ");
      for (int k = 0; k < 9; k++)
        fprintf (stderr, "%02X%s", (uint8_t)ConvertBitIntoBytes(&lc_bits[k * 8], 8), (k < 8) ? " " : "");
      fprintf (stderr, " ");
    }
    fprintf (stderr, "%s", KNRM);
  }

  if(*IrrecoverableErrors != 0)
  {
    if (type != 3) fprintf (stderr, "\n");
    fprintf (stderr, "%s", KRED);
    fprintf (stderr, " SLOT %d", state->currentslot+1);
    fprintf (stderr, " FLCO FEC ERR ");
    fprintf (stderr, "%s", KNRM);
  }


}

//externalized dmr cach - tact and slco fragment handling
uint8_t dmr_cach (dsd_opts * opts, dsd_state * state, uint8_t cach_bits[25])
{
  int i, j;
  uint8_t err = 0;
  uint8_t tact_valid = 0;
  UNUSED(tact_valid);

  bool h1, h2, h3, crc;

  //dump payload - testing
  uint8_t slco_raw_bits[68]; //raw
  uint8_t slco_bits[68]; //de-interleaved

  //tact pdu
  uint8_t tact_bits[7];
  uint8_t at = 0; //access type, set to 1 during continuous transmission mode
  uint8_t slot = 2; //tdma time slot
  uint8_t lcss = 0; //link control start stop (9.3.3) NOTE: There is no Single fragment LC defined for CACH signalling
  UNUSED2(at, slot);

  //cach_bits are already de-interleaved upon initial collection (still needs secodary slco de-interleave)
  for (i = 0; i < 7; i++)
  {
    tact_bits[i] = cach_bits[i];
  }

  //run hamming 7_4 on the tact_bits (redundant, since we do it earlier, but need the lcss)
  if ( Hamming_7_4_decode (tact_bits) )
  {
    at = tact_bits[0]; //any useful tricks with this? csbk on/off etc?
    slot = tact_bits[1]; //
    lcss = (tact_bits[2] << 1) | tact_bits[3];
    tact_valid = 1; //set to 1 for valid, else remains 0.
    //fprintf (stderr, "AT=%d LCSS=%d - ", at, lcss); //debug print
  }
  else //probably skip/memset/zeroes with else statement?
  {
    //do something?
    err = 1;
    //return (err);
  }

  //determine counter value based on lcss value
  if (lcss == 0) //run as single block/fragment NOTE: There is no Single fragment LC defined for CACH signalling (but is mentioned in the manual table)
  {
    //reset the full cach, even if we aren't going to use it, may be beneficial for next time
    state->dmr_cach_counter = 0; //first fragment, set to zero.
    memset (state->dmr_cach_fragment, 1, sizeof (state->dmr_cach_fragment));

    //seperate
    for (i = 0; i < 17; i++)
    {
      slco_raw_bits[i] = cach_bits[i+7];
    }

    //De-interleave
    int src = 0;
    for (i = 0; i < 17; i++)
    {
		  src = (i * 4) % 67;
		  slco_bits[i] = slco_raw_bits[src];
	  }
	  //slco_bits[i] = slco_raw_bits[i];

    //hamming check here
    h1 = Hamming17123 (slco_bits + 0);

    //run single - manual would suggest that though this exists, there is no support? or perhaps its manufacturer only thing?
    if (h1) ; // dmr_slco (opts, state, slco_bits); //random false positives and sets bad parms/mfid etc
    else
    {
      err = 1;
      //return (err);
    }
    return (err);
  }

  if (lcss == 1) //first block, reset counters and memset
  {
    //reset the full cach and counter
    state->dmr_cach_counter = 0;
    memset (state->dmr_cach_fragment, 1, sizeof (state->dmr_cach_fragment));
  }
  if (lcss == 3) state->dmr_cach_counter++; //continuation, so increment counter by one.
  if (lcss == 2) //final segment - assemble, de-interleave, hamming, crc, and execute
  {
    state->dmr_cach_counter = 3;
  }

  //sanity check
  if (state->dmr_cach_counter > 3) //marginal/shaky/bad signal or tuned away
  {
    //zero out complete fragment array
    lcss = 5; //toss away value
    state->dmr_cach_counter = 0;
    memset (state->dmr_cach_fragment, 1, sizeof (state->dmr_cach_fragment));
    err = 1;
    return (err);
  }

  //add fragment to array
  for (i = 0; i < 17; i++)
  {
    state->dmr_cach_fragment[state->dmr_cach_counter][i] = cach_bits[i+7];
  }

  if (lcss == 2) //last block arrived, compile, hamming, crc and send off to dmr_slco
  {
    //assemble
    for (j = 0; j < 4; j++)
    {
      for (i = 0; i < 17; i++)
      {
        slco_raw_bits[i+(17*j)] = state->dmr_cach_fragment[j][i];
      }
    }

    //De-interleave method, hamming, and crc from Boatbod OP25

    //De-interleave
    int src = 0;
    for (i = 0; i < 67; i++)
    {
		  src = (i * 4) % 67;
		  slco_bits[i] = slco_raw_bits[src];
	  }
	  slco_bits[i] = slco_raw_bits[i];

    //hamming checks here
    h1 = Hamming17123 (slco_bits + 0);
    h2 = Hamming17123 (slco_bits + 17);
    h3 = Hamming17123 (slco_bits + 34);

    // remove hamming and leave 36 bits of Short LC
    for (i = 17; i < 29; i++) {
      slco_bits[i-5] = slco_bits[i];
    }
    for (i = 34; i < 46; i++) {
      slco_bits[i-10] = slco_bits[i];
    }

    //zero out the hangover bits
    for (i = 36; i < 68; i++)
    {
      slco_bits[i] = 0;
    }

    //run crc8
    crc = crc8_ok(slco_bits, 36);

    //only run SLCO on good everything (and when CC filter is not blocking/unconfirmed)
    if (h1 && h2 && h3 && crc)
    {
      if (opts->dmr_cc_filter < 0 || opts->dmr_cc_filter > 15 ||
          (state->color_code_ok == 1 && (int)state->dmr_color_code == opts->dmr_cc_filter))
      {
        dmr_slco (opts, state, slco_bits);
      }
    }
    else
    {
      //this line break issue is wracking on my OCD for clean line breaks
      if (opts->payload == 1 && state->dmrburstL == 16 && state->currentslot == 0) ; //no line break if current slot is voice with payload enabled
      else if (opts->payload == 1 && state->dmrburstR == 16 && state->currentslot == 1) ; //no line break if current slot is voice with payload enabled
      else fprintf (stderr, "\n");
      fprintf (stderr, "%s", KRED);
      fprintf (stderr, " SLCO CRC ERR");
      fprintf (stderr, "%s", KNRM);
      if (opts->payload == 1 && state->dmrburstL == 16 && state->currentslot == 0) //if current slot is voice with payload enabled
        fprintf (stderr, "\n");
      else if (opts->payload == 1 && state->dmrburstR == 16 && state->currentslot == 1) //if current slot is voice with payload enabled
        fprintf (stderr, "\n");
    }

  }
  return (err); //return err value based on success or failure, even if we aren't checking it
}

// Return 1 when two non-zero Tier III syscodes share the same network model and net ID.
static int dmr_flco_same_t3_net (uint16_t a, uint16_t b)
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

void dmr_slco (dsd_opts * opts, dsd_state * state, uint8_t slco_bits[])
{
  long int ccfreq = 0;

  int i;
  uint8_t slco_bytes[6]; //completed byte blocks for payload print
  for (i = 0; i < 5; i++) slco_bytes[i] = (uint8_t)ConvertBitIntoBytes(&slco_bits[i*8], 8);
  slco_bytes[5] = (uint8_t)ConvertBitIntoBytes(&slco_bits[32], 4);


  //just going to decode the Short LC with all potential parameters known
  uint8_t slco = (uint8_t)ConvertBitIntoBytes(&slco_bits[0], 4);
  uint8_t  fid = (uint8_t)ConvertBitIntoBytes(&slco_bits[4], 8);
  uint16_t netsite = (uint16_t)ConvertBitIntoBytes(&slco_bits[6], 12);
  uint8_t reg = slco_bits[18]; //registration required/not required or normalchanneltype/composite cch
  uint16_t csc = (uint16_t)ConvertBitIntoBytes(&slco_bits[19], 9); //common slot counter, 0-511
  UNUSED(netsite);

  uint16_t net = 0;
	uint16_t site = 0;
  char model_str[8];
  sprintf (model_str, "%s", "");
  //activity update stuff
  uint8_t ts1_act = (uint8_t)ConvertBitIntoBytes(&slco_bits[4], 4); //activity update ts1
  uint8_t ts2_act = (uint8_t)ConvertBitIntoBytes(&slco_bits[8], 4); //activity update ts2
  uint8_t ts1_hash = (uint8_t)ConvertBitIntoBytes(&slco_bits[12], 8); //ts1 address hash (crc8) //361-1 B.3.7
  uint8_t ts2_hash = (uint8_t)ConvertBitIntoBytes(&slco_bits[20], 8); //ts2 address hash (crc8) //361-1 B.3.7

  char ts1_str[25]; sprintf (ts1_str, "%s", "");
  char ts2_str[25]; sprintf (ts2_str, "%s", "");

  if      (ts1_act == 0b0000) sprintf (ts1_str, "%s", "Idle");
  else if (ts1_act == 0b0010) sprintf (ts1_str, "%s", "Group CSBK");
  else if (ts1_act == 0b0011) sprintf (ts1_str, "%s", "Ind CSBK");
  else if (ts1_act == 0b1000) sprintf (ts1_str, "%s", "Group Voice");
  else if (ts1_act == 0b1001) sprintf (ts1_str, "%s", "Ind Voice");
  else if (ts1_act == 0b1010) sprintf (ts1_str, "%s", "Ind Data");
  else if (ts1_act == 0b1011) sprintf (ts1_str, "%s", "Group Data");
  else if (ts1_act == 0b1100) sprintf (ts1_str, "%s", "Group Emergency");
  else if (ts1_act == 0b1101) sprintf (ts1_str, "%s", "Ind Emergency");
  else                        sprintf (ts1_str, "Res %X", ts1_act);

  if      (ts2_act == 0b0000) sprintf (ts2_str, "%s", "Idle");
  else if (ts2_act == 0b0010) sprintf (ts2_str, "%s", "Group CSBK");
  else if (ts2_act == 0b0011) sprintf (ts2_str, "%s", "Ind CSBK");
  else if (ts2_act == 0b1000) sprintf (ts2_str, "%s", "Group Voice");
  else if (ts2_act == 0b1001) sprintf (ts2_str, "%s", "Ind Voice");
  else if (ts2_act == 0b1010) sprintf (ts2_str, "%s", "Ind Data");
  else if (ts2_act == 0b1011) sprintf (ts2_str, "%s", "Group Data");
  else if (ts2_act == 0b1100) sprintf (ts2_str, "%s", "Group Emergency");
  else if (ts2_act == 0b1101) sprintf (ts2_str, "%s", "Ind Emergency");
  else                        sprintf (ts2_str, "Res %X", ts2_act);

  //DMR Location Area - DMRLA
  uint16_t sub_mask = 0x1;
  uint16_t n = 1;

  int t3_accept = 1;
  //Sys_Parms
  if (slco == 0x2 || slco == 0x3)
  {
    uint16_t t3_syscode = (uint16_t)ConvertBitIntoBytes(&slco_bits[4], 14);
    if (slco == 0x2)
      dmr_cc_scan_on_t3_cc (opts, state, t3_syscode, 0);
    t3_accept = dmr_cc_scan_accept_syscode (opts, state, t3_syscode);
    dmr_parse_t3_syscode (t3_syscode, &net, &site, &n, model_str, sizeof(model_str));
    if (t3_accept)
      dmr_record_t3_syscode (state, t3_syscode, 0);
    n = dmr_effective_t3_n (opts, state, t3_syscode, n, 0);

    sub_mask = (n == 0) ? 0 : (uint16_t)((1U << n) - 1);
  }

  //Con+
  uint8_t con_netid  = (uint8_t)ConvertBitIntoBytes(&slco_bits[8], 8);
  uint8_t con_siteid = (uint8_t)ConvertBitIntoBytes(&slco_bits[16], 8);

  //Cap+
  uint8_t capsite = (uint8_t)ConvertBitIntoBytes(&slco_bits[22], 3); //Seems more consistent
  uint8_t restchannel = (uint8_t)ConvertBitIntoBytes(&slco_bits[15], 5);
  uint8_t cap_reserved = (uint8_t)ConvertBitIntoBytes(&slco_bits[20], 2); //significant value?

  //Hytera XPT
  uint8_t xpt_free = (uint8_t)ConvertBitIntoBytes(&slco_bits[12], 4); //free repeater
  //the next two per SDRTrunk, but only 0 values ever observed here
  uint8_t xpt_pri  = (uint8_t)ConvertBitIntoBytes(&slco_bits[16], 4); //priority repeater
  uint8_t xpt_hash = (uint8_t)ConvertBitIntoBytes(&slco_bits[20], 8); //priority TG hash

  static int s_slco_cap_valid = 0;
  static uint8_t s_slco_cap_site = 0;
  static uint8_t s_slco_cap_rest = 0;
  static uint8_t s_slco_cap_rs = 0;
  int slco_cap_suppress = 0;
  if (slco == 0xF && fid == 0x10)
  {
    if (opts->payload == 0 && s_slco_cap_valid &&
        state->dmr_rest_channel != -1 &&
        s_slco_cap_site == capsite &&
        s_slco_cap_rest == restchannel &&
        s_slco_cap_rs == cap_reserved)
    {
      slco_cap_suppress = 1;
    }
    else
    {
      s_slco_cap_valid = 1;
      s_slco_cap_site = capsite;
      s_slco_cap_rest = restchannel;
      s_slco_cap_rs = cap_reserved;
    }
  }
  else
  {
    s_slco_cap_valid = 0;
  }

  //initial line break
  if (!slco_cap_suppress)
  {
    fprintf (stderr, "\n");
    fprintf (stderr, "%s", KYEL);
  }

  if (slco == 0x2) //C_SYS_Parms
  {
    uint16_t syscode = (uint16_t)ConvertBitIntoBytes(&slco_bits[4], 14);
    if (t3_accept)
    {
      if (state->dmr_t3_syscode != syscode)
      {
        if (!dmr_flco_same_t3_net((uint16_t)state->dmr_t3_syscode, syscode))
        {
          state->dmr_is_ras = 0;
          state->dmr_ras_status = 0;
          state->dmr_branding[0] = 0;
          state->dmr_mfid = -1;
        }
        state->dmr_neighbor_count = 0;
        dmr_active_channel_clear (state);
        dmr_known_channels_clear (state);
      }
      state->dmr_rest_channel = -1;
      state->dmr_t3_syscode = syscode;
      if (state->dmr_branding_sub[0] != 0)
      {
        state->dmr_branding[0] = 0;
        state->dmr_branding_sub[0] = 0;
        state->dmr_mfid = -1;
      }
    }
    if (n != 0) fprintf (stderr, " SLC_C_SYS_PARMS: %s; Net ID: %d; Site ID: %d.%d; Reg Req: %d; CSC: %d;", model_str, net+1, (site>>n)+1, (site & sub_mask)+1, reg, csc);
    else fprintf (stderr, " SLC_C_SYS_PARMS: %s; Net ID: %d; Site ID: %d; Reg Req: %d;", model_str, net, site, reg);
    fprintf (stderr, " SYS: %04X;", syscode); //#192

    //add string for ncurses terminal display
    if (t3_accept)
      dmr_refresh_t3_site_parms (opts, state);

    if (t3_accept && !dmr_cc_scan_is_settling (opts))
    {
      //if using rigctl we can set an unknown or updated cc frequency by polling rigctl for the current frequency
      if (opts->use_rigctl == 1 && opts->p25_is_tuned == 0)
      {
        ccfreq = trunk_get_current_freq (opts, state);
        trunk_set_cc_freq_if_valid (opts, state, ccfreq);
      }
      if (opts->audio_in_type == 3 && opts->p25_is_tuned == 0)
      {
        ccfreq = (long int)opts->rtlsdr_center_freq;
        trunk_set_cc_freq_if_valid (opts, state, ccfreq);
      }
    }

    dmr_lcn_finder_on_t3_syscode (opts, state, syscode);
    dmr_lcn_finder_on_t3_cc (opts, state, syscode);

  }
  else if (slco == 0x3) //P_SYS_Parms
  {
    uint16_t syscode = (uint16_t)ConvertBitIntoBytes(&slco_bits[4], 14);
    if (t3_accept)
    {
      if (state->dmr_t3_syscode != syscode)
      {
        if (!dmr_flco_same_t3_net((uint16_t)state->dmr_t3_syscode, syscode))
        {
          state->dmr_is_ras = 0;
          state->dmr_ras_status = 0;
          state->dmr_branding[0] = 0;
          state->dmr_mfid = -1;
        }
        state->dmr_neighbor_count = 0;
        dmr_active_channel_clear (state);
        dmr_known_channels_clear (state);
      }
      state->dmr_rest_channel = -1;
      state->dmr_t3_syscode = syscode;
      if (state->dmr_branding_sub[0] != 0)
      {
        state->dmr_branding[0] = 0;
        state->dmr_branding_sub[0] = 0;
        state->dmr_mfid = -1;
      }
    }
    if (n != 0) fprintf (stderr, " SLC_P_SYS_PARMS: %s; Net ID: %d; Site ID: %d.%d; Comp CC: %d;", model_str, net+1, (site>>n)+1, (site & sub_mask)+1, reg);
    else fprintf (stderr, " SLC_P_SYS_PARMS: %s; Net ID: %d; Site ID: %d;", model_str, net, site);
    fprintf (stderr, " SYS: %04X;", syscode); //#192

    //add string for ncurses terminal display
    if (t3_accept)
      dmr_refresh_t3_site_parms (opts, state);
    dmr_lcn_finder_on_t3_syscode (opts, state, syscode);
  }
  else if (slco == 0x0) //null
  {
    fprintf (stderr, " SLCO NULL ");
    if (opts->dmr_cc_scan == 0)
    {
      state->dmr_rest_channel = -1;
      if (opts->p25_is_tuned == 0)
      {
        if (state->dmr_branding_sub[0] != 0 || state->dmr_t3_syscode != 0 ||
            state->dmr_cap_known_lsn_mask != 0 || state->dmr_t3_known_chan_count > 0)
        {
          dmr_active_channel_clear (state);
          dmr_known_channels_clear (state);
        }
        if (state->dmr_branding_sub[0] != 0 || state->dmr_t3_syscode != 0)
        {
          state->dmr_is_ras = 0;
          state->dmr_ras_status = 0;
        }
        state->dmr_branding[0] = 0;
        state->dmr_branding_sub[0] = 0;
        state->dmr_site_parms[0] = 0;
        state->dmr_t3_syscode = 0;
        state->dmr_neighbor_count = 0;
        if (opts->p25_trunk == 0)
          state->p25_cc_freq = 0;
        trunk_reset_dmr_channel_state();
      }
    }
  }
  else if (slco == 0x1)
  {
    fprintf (stderr, " Activity Update"); //102 361-2 7.1.3.2
    fprintf (stderr, " TS1: %s; Hash: %d;", ts1_str, ts1_hash);
    fprintf (stderr, " TS2: %s; Hash: %d;", ts2_str, ts2_hash);
    if (opts->dmr_cc_scan == 0)
    {
      state->dmr_rest_channel = -1;
      if (opts->p25_is_tuned == 0)
      {
        if (state->dmr_branding_sub[0] != 0 || state->dmr_t3_syscode != 0 ||
            state->dmr_cap_known_lsn_mask != 0 || state->dmr_t3_known_chan_count > 0)
        {
          dmr_active_channel_clear (state);
          dmr_known_channels_clear (state);
        }
        if (state->dmr_branding_sub[0] != 0 || state->dmr_t3_syscode != 0)
        {
          state->dmr_is_ras = 0;
          state->dmr_ras_status = 0;
        }
        state->dmr_branding[0] = 0;
        state->dmr_branding_sub[0] = 0;
        state->dmr_site_parms[0] = 0;
        state->dmr_t3_syscode = 0;
        state->dmr_neighbor_count = 0;
        if (opts->p25_trunk == 0)
          state->p25_cc_freq = 0;
        trunk_reset_dmr_channel_state();
      }
    }
  }
  else if (slco == 0x9)
  {
    fprintf (stderr, " SLCO Connect Plus Traffic Channel - Net ID: %d Site ID: %d", con_netid, con_siteid);
    if (opts->dmr_cc_scan == 0)
    {
      if (state->dmr_t3_syscode != 0 || strncmp (state->dmr_branding_sub, "Cap+", 4) == 0 ||
          state->dmr_cap_known_lsn_mask != 0 || state->dmr_t3_known_chan_count > 0)
      {
        dmr_active_channel_clear (state);
        dmr_known_channels_clear (state);
      }
      state->dmr_rest_channel = -1;
      if (state->dmr_t3_syscode != 0)
        state->dmr_neighbor_count = 0;
      state->dmr_t3_syscode = 0;
      sprintf (state->dmr_site_parms, "%d-%d ", con_netid, con_siteid);
    }
  }

  else if (slco == 0xA)
  {
    fprintf (stderr, " SLCO Connect Plus Control Channel - Net ID: %d Site ID: %d", con_netid, con_siteid);
    if (opts->dmr_cc_scan == 0)
    {
      if (state->dmr_t3_syscode != 0 || strncmp (state->dmr_branding_sub, "Cap+", 4) == 0 ||
          state->dmr_cap_known_lsn_mask != 0 || state->dmr_t3_known_chan_count > 0)
      {
        dmr_active_channel_clear (state);
        dmr_known_channels_clear (state);
      }
      state->dmr_rest_channel = -1;
      if (state->dmr_t3_syscode != 0)
        state->dmr_neighbor_count = 0;
      state->dmr_t3_syscode = 0;
      sprintf (state->dmr_site_parms, "%d-%d ", con_netid, con_siteid);

      //if using rigctl we can set an unknown cc frequency by polling rigctl for the current frequency
      if (opts->use_rigctl == 1 && opts->p25_is_tuned == 0)
      {
        ccfreq = trunk_get_current_freq (opts, state);
        trunk_set_cc_freq_if_valid (opts, state, ccfreq);
      }

      //if using rtl input, we can ask for the current frequency tuned
      if (opts->audio_in_type == 3 && opts->p25_is_tuned == 0)
      {
        ccfreq = (long int)opts->rtlsdr_center_freq;
        trunk_set_cc_freq_if_valid (opts, state, ccfreq);
      }

      //if on Con+ control channel and no activity in this window
      if ( (time(NULL) - state->last_vc_sync_time) > 2 ) //may use last_cc_sync_time instead
        rotate_symbol_out_file(opts, state);
    }
  }

  else if (slco == 0x5)
  {
    uint32_t unk = (uint32_t)ConvertBitIntoBytes(&slco_bits[4], 24);
    fprintf (stderr, " SLCO Caltta: %06X;", unk);
    if (opts->dmr_cc_scan == 0 && state->dmr_branding_sub[0] == 0)
      snprintf (state->dmr_branding, sizeof(state->dmr_branding), "%s", "Caltta");
  }

  else if (slco == 0xE)
  {
    if (opts->dmr_cc_scan == 0)
      state->dmr_rest_channel = -1;
    uint32_t update_tgt = (uint32_t)ConvertBitIntoBytes(&slco_bits[4], 24);
    {
      char tgt_s[16];
      fprintf (stderr, " SLCO Capacity Max Activity Update; TGT: %s;",
               dmr_format_id(opts, update_tgt, tgt_s, sizeof(tgt_s), 0));
    }
  }

  else if (slco == 0xF) //This opcode has also been observed on Cap Max Payload Channels
  {
    if (fid == 0x10) //small chance this could trigger on Capacity Max if it also carries and has a LPCN 0x10X value
    {
      if (!slco_cap_suppress)
        fprintf (stderr, " SLCO Capacity Plus Site: %d - Rest LSN: %d - RS: %02X", capsite, restchannel, cap_reserved);
      if (opts->dmr_cc_scan == 0 && strncmp(state->dmr_site_parms, "TIII", 4) != 0 && restchannel >= 1 && restchannel <= 16)
      {
        if (state->dmr_t3_syscode != 0 || strncmp (state->dmr_branding_sub, "XPT", 3) == 0 || state->dmr_xpt_free_lcn != -1)
        {
          state->dmr_t3_syscode = 0;
          state->dmr_neighbor_count = 0;
          dmr_active_channel_clear (state);
          dmr_known_channels_clear (state);
        }
        state->dmr_rest_channel = restchannel;
        dmr_cap_clear_lsn (state, restchannel);
        state->dmr_mfid = 0x10;
        sprintf (state->dmr_branding, "%s", "Motorola");
        sprintf (state->dmr_branding_sub, "%s", "Cap+ ");
        if (capsite > 0)
        {
          char new_site[32];
          snprintf (new_site, sizeof(new_site), "Site %d; ", capsite);
          if (strncmp(state->dmr_site_parms, "Site ", 5) == 0 && strcmp(state->dmr_site_parms, new_site) != 0)
          {
            dmr_active_channel_clear (state);
            dmr_known_channels_clear (state);
          }
          sprintf (state->dmr_site_parms, "%s", new_site);
        }
        else if (strncmp(state->dmr_site_parms, "Site ", 5) != 0)
          state->dmr_site_parms[0] = 0;
        if (state->trunk_chan_map[restchannel] != 0)
          state->p25_cc_freq = state->trunk_chan_map[restchannel];
        dmr_lcn_finder_on_cap_rest (opts, state, restchannel);
      }

      //extra handling for TG hold while trunking enabled
      if (state->tg_hold != 0 && opts->p25_trunk == 1 && !dmr_lcn_finder_blocks_trunking(opts)) //logic seems to be fixed now for new rest lsn logic and other considerations
      {
        //debug
        // fprintf (stderr, " TG HOLD Both Slots Busy Check; ");

        //if both slots have some cobination of vlc, pi, voice, or tlc
        int busy = 0;
        if ( (state->dmrburstL == 16 || state->dmrburstL == 0 || state->dmrburstL == 1 || state->dmrburstL == 2) &&
            (state->dmrburstR == 16 || state->dmrburstR == 0 || state->dmrburstR == 1 || state->dmrburstR == 2)) busy = 1;
        if (busy)
        {

          //debug
          // fprintf (stderr, " Busy; ");

          //but nether is the TG on hold
          if ( (state->tg_hold != state->lasttg) && (state->tg_hold != state->lasttgR) )
          {
            //debug
            // fprintf (stderr, " Neither Slot is TG on Hold; ");

            //assign to cc freq if available -- move to right before needed for new logic on rest lsn
            if (restchannel >= 1 && restchannel <= 16 && state->trunk_chan_map[restchannel] != 0)
            {
              state->p25_cc_freq = state->trunk_chan_map[restchannel];
            }

            //tune to the current rest channel so we can observe its channel status csbks for the TG on hold
            if (state->p25_cc_freq != 0)
            {
              //RIGCTL
              if (opts->use_rigctl == 1)
              {
                dmr_flush_slots_before_retune (opts, state);
                if (opts->setmod_bw != 0 ) SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
                SetFreq(opts->rigctl_sockfd, state->p25_cc_freq);
                state->color_code_ok = 0;
                state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
                opts->p25_is_tuned = 0;
                state->last_cc_sync_time = time(NULL);
              }

              //rtl
              else if (opts->audio_in_type == 3)
              {
                #ifdef USE_RTLSDR
                dmr_flush_slots_before_retune (opts, state);
                rtl_dev_tune (opts, state->p25_cc_freq);
                state->color_code_ok = 0;
                state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
                opts->p25_is_tuned = 0;
                state->last_cc_sync_time = time(NULL);
                #endif
              }
            }
          }
        }
      }

    }

    //cap max current channel and slot assignment, seems to be a continuation of the SLCO 0xE
    //activity update slow link control that has the full value of the target in it
    else
    {
      uint16_t capmax_channel = (uint16_t)ConvertBitIntoBytes(&slco_bits[4], 12);
      uint8_t capmax_slot = slco_bits[16] + 1;
      uint16_t capmax_other = (uint16_t)ConvertBitIntoBytes(&slco_bits[17], 11);
      fprintf (stderr, " SLCO Capacity Max Activity Update LPCN: %d; Slot: %d; ", capmax_channel, capmax_slot);
      if (capmax_other != 0)
        fprintf (stderr, " ??: %d;", capmax_other);
    }

  }
  else if (slco == 0x08)
  {
    //The Priority Repeater and Priority Hash values stem from SDRTrunk, but I've never seen these values not be zeroes
    fprintf (stderr, " SLCO Hytera XPT - Free LCN %d - PRI LCN %d - PRI HASH: %02X", xpt_free, xpt_pri, xpt_hash);
    //NOTE: on really busy systems, this free repeater assignment can lag due to the 4 TS requirment to get SLC
    // fprintf (stderr, " SLCO Hytera XPT - Free LCN %d ", xpt_free);

    if (opts->dmr_cc_scan == 0)
    {
      if (state->dmr_t3_syscode != 0 || strncmp (state->dmr_branding_sub, "XPT", 3) != 0 ||
          state->dmr_rest_channel != -1 || state->dmr_t3_known_chan_count > 0)
      {
        dmr_active_channel_clear (state);
        dmr_known_channels_clear (state);
      }
      state->dmr_rest_channel = -1;
      if (state->dmr_t3_syscode != 0)
        state->dmr_neighbor_count = 0;
      state->dmr_t3_syscode = 0;
      state->dmr_mfid = 0x68;
      sprintf (state->dmr_branding, "%s", "Hytera");
      sprintf (state->dmr_branding_sub, "XPT ");
      state->dmr_xpt_free_lcn = (xpt_free >= 1 && xpt_free <= 8) ? (int)xpt_free : -1;
      if (xpt_free >= 1 && xpt_free <= 8)
        dmr_cap_record_known_lsn (state, (int)xpt_free * 2 - 1);

      //add string for ncurses terminal display
      state->dmr_site_parms[0] = '\0';
      dmr_lcn_finder_on_xpt_free (opts, state, (int)xpt_free);

      //extra handling for TG hold while trunking enabled
      if (state->tg_hold != 0 && opts->p25_trunk == 1 && !dmr_lcn_finder_blocks_trunking(opts) && !(trunk_csv_is_cap_plus(state) && state->dmr_rest_channel == -1))
      {
        //if both slots are voice,
        if (state->dmrburstL == 16 && state->dmrburstR == 16)
        {
          //but nether is the TG on hold
          if ( (state->tg_hold != state->lasttg) && (state->tg_hold != state->lasttgR) )
          {
            //check to see if the XPT free LCN is available in the map
            if (xpt_free >= 1 && xpt_free <= 8 && state->trunk_chan_map[xpt_free] != 0)
            {
              state->p25_cc_freq = state->trunk_chan_map[xpt_free];
            }

            //tune to the current rest channel so we can observe its channel status csbks for the TG on hold
            if (state->p25_cc_freq != 0)
            {
              //RIGCTL
              if (opts->use_rigctl == 1)
              {
                dmr_flush_slots_before_retune (opts, state);
                if (opts->setmod_bw != 0 ) SetModulation(opts->rigctl_sockfd, opts->setmod_bw);
                SetFreq(opts->rigctl_sockfd, state->p25_cc_freq);
                state->color_code_ok = 0;
                state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
                opts->p25_is_tuned = 0;
                state->last_cc_sync_time = time(NULL);
              }

              //rtl
              else if (opts->audio_in_type == 3)
              {
                #ifdef USE_RTLSDR
                dmr_flush_slots_before_retune (opts, state);
                rtl_dev_tune (opts, state->p25_cc_freq);
                state->color_code_ok = 0;
                state->p25_vc_freq[0] = state->p25_vc_freq[1] = 0;
                opts->p25_is_tuned = 0;
                state->last_cc_sync_time = time(NULL);
                #endif
              }
            }
          }
        }
      }
    }
  }

  else
  {
    fprintf (stderr, " SLCO Unknown - %d [%02X %02X %02X %02X %02X] ",
             slco, slco_bytes[0], slco_bytes[1], slco_bytes[2], slco_bytes[3], slco_bytes[4]);
  }

  if (opts->payload == 1 && slco != 0) //if not SLCO NULL
  {
    fprintf (stderr, "\n SLCO Completed Block ");
    for (i = 0; i < 5; i++)
    {
      fprintf (stderr, "[%02X]", slco_bytes[i]);
    }
    fprintf (stderr, "\n"); //if its a voice frame, we need the line break
  }

  if (!slco_cap_suppress)
    fprintf (stderr, "%s", KNRM);

}
