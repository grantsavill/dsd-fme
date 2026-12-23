/*-------------------------------------------------------------------------------
 * dmr_bs.c
 * DMR Data (1/2, 3/4, 1) PDU Decoding
 *
 * LWVMOBILE
 * 2022-12 DSD-FME Florida Man Edition
 *-----------------------------------------------------------------------------*/

#include "dsd.h"

//convert a value that is stored as a string decimal into a decimal uint16_t
uint16_t convert_hex_to_dec(uint16_t input)
{
  char num_str[10];
  memset (num_str, 0, sizeof(num_str));
  sprintf (num_str, "%X", input);
  input = 0;
  sscanf (num_str, "%hd", &input);
  return input;
}

void utf16_to_text (dsd_state * state, uint8_t wr, uint16_t len, uint8_t * input)
{
  uint8_t slot = state->currentslot;
  if (wr == 1)
    sprintf (state->event_history_s[slot].Event_History_Items[0].text_message, "%s", ""); //full text string
  // fprintf (stderr, "\n UTF16 Text: ");
  uint16_t ch16 = 0;
  for (uint16_t i = 0; i < len; i += 2)
  {
    ch16 = (uint16_t)input[i+0];
    ch16 <<= 8;
    ch16 |= (uint16_t)input[i+1];
    // fprintf (stderr, " %04X; ", ch16); //debug for raw values to check grouping for offset

    if (ch16 >= 0x20 && ch16 != 0x040D) //if not a linebreak or terminal commmands
      fprintf (stderr, "%lc", ch16);
    else if (ch16 == 0) //if padding (0 could also indicate end of text terminator?)
      fprintf (stderr, "_");
    else if (ch16 == 0x040D) //Ѝ or 0x040D may be ETLF
      fprintf (stderr, " / ");
    else fprintf (stderr, "-");

    //convert to ascii range (will break eastern langauge, but can't do much about that right now)
    char c[2]; c[0] = (char)input[i+1]; c[1] = 0;

    //short version (disabled)
    // if (wr == 1 && i < 76 && input[i] == 0 && input[i+1] < 0x7F && input[i+1] >= 0x20)
    //   strcat (state->dmr_lrrp_gps[slot], c);

    //this is the long version, complete message for logging purposes
    if (wr == 1 && input[i] == 0 && input[i+1] < 0x7F && input[i+1] >= 0x20)
      strcat (state->event_history_s[slot].Event_History_Items[0].text_message, c);

  }

  //add elipses to indicate this is possibly truncated
  // if (wr == 1)
  //   strcat (state->dmr_lrrp_gps[slot], "...");

  //debug
  // if (wr == 1)
  //   fprintf (stderr, "%s", state->dmr_lrrp_gps[slot]);
}

void utf8_to_text (dsd_state * state, uint8_t wr, uint16_t len, uint8_t * input)
{
  if (state == NULL)
    return;

  uint8_t slot = state->currentslot & 1;

  if (input == NULL || len == 0)
    return;

  uint16_t non_null = 0;
  uint16_t printable = 0;
  uint16_t alnum = 0;
  uint16_t cur_run = 0;
  uint16_t max_run = 0;
  for (uint16_t i = 0; i < len; i++)
  {
    uint8_t b = input[i];
    if (b != 0)
      non_null++;
    if ((b >= 0x20 && b < 0x7F) || b == '\r' || b == '\n' || b == '\t')
      printable++;
    if ((b >= '0' && b <= '9') || (b >= 'A' && b <= 'Z') || (b >= 'a' && b <= 'z'))
      alnum++;
    if (b >= 0x20 && b < 0x7F)
    {
      cur_run++;
      if (cur_run > max_run)
        max_run = cur_run;
    }
    else
      cur_run = 0;
  }

  if (wr == 1)
  {
    if (printable == 0)
      return;
  }
  else
  {
    if (!(non_null > 0 && alnum >= 2 && (printable * 4) >= (non_null * 3) &&
          (max_run >= 3 || (non_null >= 2 && printable == non_null))))
      return;
  }

  char * hist_msg = NULL;
  size_t hist_len = 0;
  size_t hist_cap = 0;
  if (wr == 1 && state->event_history_s != NULL)
  {
    hist_msg = state->event_history_s[slot].Event_History_Items[0].text_message;
    hist_msg[0] = '\0';
    hist_cap = sizeof(state->event_history_s[slot].Event_History_Items[0].text_message) - 1;
  }

  fprintf (stderr, "\n UTF8 Text: ");

  for (uint16_t i = 0; i < len; i++)
  {
    if (input[i] >= 0x20 && input[i] < 0x7F) //if not a linebreak or terminal commmands
      fprintf (stderr, "%c", input[i]);
    else if (input[i] == 0) //if padding (0 could also indicate end of text terminator?)
      fprintf (stderr, "_");
    // else if (input[i] == 0x03) //ASCII end of text (observed on the NMEA LOCN ones anyways)
    //   break;
    else fprintf (stderr, "-");

    //for now, just rip the first 40 or so chars lower byte value
    //in the ASCII Range (should be alright for a quick visual)
    // if (wr == 1 && i < 38 && c < 0x7F && c >= 0x20)
    //   strcat (state->dmr_lrrp_gps[slot], &c);

    //this is the long version, complete message for logging purposes
    if (hist_msg != NULL && input[i] < 0x7F && input[i] >= 0x20 && hist_len < hist_cap)
    {
      hist_msg[hist_len++] = (char)input[i];
      hist_msg[hist_len] = '\0';
    }

  }

  //add elipses to indicate this is possibly truncated
  // if (wr == 1)
  //   strcat (state->dmr_lrrp_gps[slot], "...");

}

void dmr_log_hex (const char * label, const uint8_t * buf, size_t len)
{
  if (buf == NULL || len == 0)
    return;
  fprintf (stderr, "\n %s (%zuB): ", (label != NULL) ? label : "Payload", len);
  for (size_t i = 0; i < len; i++)
    fprintf (stderr, "%02X%s", buf[i], (i + 1 < len) ? " " : "");
}

void dmr_sd_pdu (dsd_opts * opts, dsd_state * state, uint16_t len, uint8_t * DMR_PDU)
{

  uint8_t slot = state->currentslot;
  uint16_t offset = 0; //sanity check of sorts, prevent extra long line print outs in the console
  if (len > 23)
    offset = 23;

  // if (DMR_PDU[0] == 0x01) //found some on another system that is 00 here, and not a Loction
  if (state->data_header_format[state->currentslot] == 13) //only short data: defined format (testing)
  {
    utf8_to_text(state, 0, len-offset, DMR_PDU+offset);
    if (dmr_locn(opts, state, len, DMR_PDU))
    {
      sprintf (state->event_history_s[slot].Event_History_Items[0].gps_s, "%s", state->dmr_lrrp_gps[slot]);
      state->event_history_s[slot].Event_History_Items[0].color_pair = 4; //Remus, add this line to a decode to change its line color
    }
  }
  else
  {
    if (len >= (127*18)) len = 127*18; //sanity check of sorts, prevent extra long line print outs in the console
    utf8_to_text(state, 0, len, DMR_PDU); //generic catch-all to see if anything relevant is there
    // utf16_to_text(state, 0, len, DMR_PDU); //generic catch-all to see if anything relevant is there
    if (opts->payload == 0 && len > 0 && !state->dmr_pdu_crc_err[slot & 1])
      dmr_log_hex ("Short Data Payload", DMR_PDU, len);
  }

  //dump to event history
  const dsd_opts * fmt_opts = (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 ||
                               strcmp(state->dmr_branding_sub, "XPT ") == 0 ||
                               state->dmr_rest_channel > 0) ? NULL : opts;
  uint32_t source = state->dmr_lrrp_source[slot];
  uint32_t target = state->dmr_lrrp_target[slot];
  char src_s[16], tgt_s[16];
  char comp_string[500]; memset (comp_string, 0, sizeof(comp_string));
  sprintf (comp_string, "Short Data SRC: %s; TGT: %s; ",
           dmr_format_id(fmt_opts, source, src_s, sizeof(src_s), 0),
           dmr_format_id(fmt_opts, target, tgt_s, sizeof(tgt_s), 0));
  watchdog_event_datacall (opts, state, source, target, comp_string, slot);

}

//reading ETSI, seems like these aren't compressed, just that they are preset indexed values on the radio
void dmr_udp_comp_pdu (dsd_opts * opts, dsd_state * state, uint16_t len, uint8_t * DMR_PDU)
{
  if (DMR_PDU == NULL || len < 5)
    return;

  uint16_t ipid = (DMR_PDU[0] << 8) | DMR_PDU[1];
  uint16_t said = (DMR_PDU[2] >> 4) & 0xF;
  uint16_t daid = (DMR_PDU[2] >> 0) & 0xF;

  //the manual shows this is the lsb and msb of the header compression 'opcode', but only zero is defined
  uint8_t  op1  = (DMR_PDU[3] >> 7) & 1;
  uint8_t  op2  = (DMR_PDU[4] >> 7) & 1;
  uint8_t opcode = (op1 << 1) | op2;

  uint8_t  spid  = (DMR_PDU[3] >> 0) & 0x7F;
  uint8_t  dpid  = (DMR_PDU[4] >> 0) & 0x7F;

  //configure SAID / DAID string
  char addrstring[2][35]; memset(addrstring, 0, sizeof(addrstring));

  //said
  if (said == 0)
    sprintf (addrstring[0], "%s", "Radio Network");
  else if (said == 1)
    sprintf (addrstring[0], "%s", "Ethernet");
  else if (said > 1 && said < 11)
    sprintf (addrstring[0], "%s", "Reserved");
  else
    sprintf (addrstring[0], "%s", "Manufacturer Specific");

  //daid
  if (daid == 0)
    sprintf (addrstring[1], "%s", "Radio Network");
  else if (daid == 1)
    sprintf (addrstring[1], "%s", "Ethernet");
  else if (daid == 2)
    sprintf (addrstring[1], "%s", "Group Network");
  else if (daid > 2 && daid < 11)
    sprintf (addrstring[1], "%s", "Reserved");
  else
    sprintf (addrstring[1], "%s", "Manufacturer Specific");

  //according to ETSI, if spid and/or dpid is zero, their respective port is defined in this header, otherwise, they are preset indexed values

  //look for and set optional port values and the ptr value to start of data
  uint16_t ptr = 5;

  if (spid == 0 && dpid == 0)
  {
    if (len >= 9)
    {
      spid = (DMR_PDU[5] << 8) | DMR_PDU[6];
      dpid = (DMR_PDU[7] << 8) | DMR_PDU[8];
      ptr = 9;
    }
    else
      ptr = len;
  }
  else if (spid == 0)
  {
    if (len >= 7)
    {
      spid = (DMR_PDU[5] << 8) | DMR_PDU[6];
      ptr = 7;
    }
    else
      ptr = len;
  }
  else if (dpid == 0)
  {
    if (len >= 7)
    {
      dpid = (DMR_PDU[5] << 8) | DMR_PDU[6];
      ptr = 7;
    }
    else
      ptr = len;
  }
  else ptr = 5;

  char portstring[2][35]; memset(portstring, 0, sizeof(portstring));

  //spid
  if (spid == 1)
  {
    // spid = 5016;
    sprintf (portstring[0], "%s", "UTF-16BE Text Message");
  }
  else if (spid == 2)
  {
    // spid = 5017;
    sprintf (portstring[0], "%s", "Location Interface Protocol");
  }
  else if (spid > 2 && spid < 191)
  {
    // spid = spid;
    sprintf (portstring[0], "%s", "Reserved");
  }
  else
  {
    // spid = spid;
    sprintf (portstring[0], "%s", "Manufacturer Specific");
  }

  //dpid
  if (dpid == 1)
  {
    // dpid = 5016;
    sprintf (portstring[1], "%s", "UTF-16BE Text Message");
  }
  else if (dpid == 2)
  {
    // dpid = 5017;
    sprintf (portstring[1], "%s", "Location Interface Protocol");
  }
  else if (dpid > 2 && dpid < 191)
  {
    // dpid = dpid;
    sprintf (portstring[1], "%s", "Reserved");
  }
  else
  {
    // dpid = dpid;
    sprintf (portstring[1], "%s", "Manufacturer Specific");
  }

  fprintf (stderr, "\n Compressed IP Idx: %d; Opcode: %d; Src Idx: %d (%s); Dst Idx: %d (%s); ", ipid, opcode, said, addrstring[0], daid, addrstring[1]);
  fprintf (stderr, "\n Src Port Idx: %d (%s); Dst Port Idx: %d (%s); ", spid, portstring[0], dpid, portstring[1]);

  //sanity check
  uint16_t payload_len = (len > ptr) ? (uint16_t)(len - ptr) : 0;

  //decode known types
  if (spid == 1 || dpid == 1)
  {
    if (payload_len > 0)
      utf16_to_text(state, 1, payload_len, DMR_PDU+ptr); //assumming text starts right at the ptr value
  }
  else if (spid == 2 || dpid == 2)
  {
    //untested
    if (payload_len > 0)
    {
      uint8_t bits[127*8]; memset(bits, 0, sizeof(bits));
      uint16_t lip_len = (payload_len > 127) ? 127 : payload_len;
      unpack_byte_array_into_bit_array(DMR_PDU+ptr, bits, lip_len*sizeof(uint8_t));
      lip_protocol_decoder(opts, state, bits);
    }
  }
  else
  {
    fprintf (stderr, "Unknown Decode Format;");
    if (payload_len > 0 && !state->dmr_pdu_crc_err[state->currentslot & 1])
      dmr_log_hex ("CompIP Payload", DMR_PDU + ptr, payload_len);
  }

  uint8_t slot = 0;
  if (state->currentslot == 1)
    slot = 1;

  char comp_string[500]; memset (comp_string, 0, sizeof(comp_string));

  //use data header source and target instead of idx values
  const dsd_opts * fmt_opts = (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 ||
                               strcmp(state->dmr_branding_sub, "XPT ") == 0 ||
                               state->dmr_rest_channel > 0) ? NULL : opts;
  uint32_t source = state->dmr_lrrp_source[slot];
  uint32_t target = state->dmr_lrrp_target[slot];
  char src_s[16], tgt_s[16];
  sprintf (comp_string, "IPC Call; SRC: %s; TGT: %s; %s",
           dmr_format_id(fmt_opts, source, src_s, sizeof(src_s), 0),
           dmr_format_id(fmt_opts, target, tgt_s, sizeof(tgt_s), 0),
           (dpid == 1 || dpid == 2) ? portstring[1] : portstring[0]);
  // sprintf (comp_string, "IPC: %d; OP: %d; SRC: %d:%d (%s):(%s); DST: %d:%d (%s):(%s); ", ipid, opcode, said, spid, addrstring[0], portstring[0], daid, dpid, addrstring[1], portstring[1]);
  watchdog_event_datacall (opts, state, source, target, comp_string, slot);

}

//IP PDU header decode and port forward to appropriate decoder
void decode_ip_pdu (dsd_opts * opts, dsd_state * state, uint16_t len, uint8_t * input)
{
  if (input == NULL || len < 20)
    return;

  uint8_t slot = state->currentslot;
  int skip_ev = 0;

  //the IPv4 Header
  uint8_t version = input[0] >> 4; //may need to read ahead and get this value before coming here
  uint8_t ihl = input[0] & 0xF; //decompressed value is 0x05 (may need to check this before preceeding)
  uint8_t tos = input[1]; //0
  uint16_t tlen = (input[2] << 8) | input[3]; //IPv4 header length (20 bytes) + UDP header length (5 bytes) + Packet Data
  uint16_t iden = (input[4] << 8) | input[5];
  uint8_t ipf = input[6] >> 5; //0
  uint16_t offset = ((input[6] & 0x1F) << 8) | input[7]; //0
  uint8_t ttl = input[8]; //should be 0x40 (64)
  uint8_t prot = input[9];
  uint16_t hsum = (input[10] << 8) | input[11];

  if (opts->payload == 1)
    fprintf (stderr, "\n IPv%d; IHL: %d; Type of Service: %d; Total Len: %d; IP ID: %04X; Flags: %X;\n Fragment Offset: %d; TTL: %d; Protocol: 0x%02X; Checksum: %04X; PDU Len: %d;", version, ihl, tos, tlen, iden, ipf, offset, ttl, prot, hsum, len);

  //take a look at the src, dst, and port indicated (assuming both ports will match)
  uint32_t src24 = (input[13] << 16) | (input[14] << 8) | input[15];
  uint32_t dst24 = (input[17] << 16) | (input[18] << 8) | input[19];
  uint16_t port1 = 0;
  uint16_t port2 = 0;
  if (len >= 24)
  {
    port1 = (input[20] << 8) | input[21];
    port2 = (input[22] << 8) | input[23];
  }
  fprintf (stderr, "\n SRC(24): %08d; IP: %03d.%03d.%03d.%03d; ", src24, input[12], input[13], input[14], input[15]);
  if (prot == 0x11 && len >= 24) fprintf (stderr, "Port: %04d; ", port1);
  fprintf (stderr, "\n DST(24): %08d; IP: %03d.%03d.%03d.%03d; ", dst24, input[16], input[17], input[18], input[19]);
  if (prot == 0x11 && len >= 24) fprintf (stderr, "Port: %04d; ", port2);

  //IP Protocol List: https://en.wikipedia.org/wiki/List_of_IP_protocol_numbers
  if (prot == 0x01) //ICMP
  {
    if (len < 24)
    {
      fprintf (stderr, "\n ICMP Protocol; Truncated (%uB);", (unsigned)len);
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "ICMP (%u->%u) Truncated", src24, dst24);
    }
    else
    {
      uint8_t icmp_type = input[20];
      uint8_t icmp_code = input[21];
      uint16_t icmp_chk = port2;
      fprintf (stderr, "\n ICMP Protocol; Type: %02X; Code: %02X; Checksum: %02X;", icmp_type, icmp_code, icmp_chk);
      if (icmp_type == 3)
      {
        fprintf (stderr, " Destination");
        if (icmp_code == 0)
          fprintf (stderr, " Network");
        else if (icmp_code == 1)
          fprintf (stderr, " Host");
        else if (icmp_code == 2)
          fprintf (stderr, " Protocol");
        else if (icmp_code == 3)
          fprintf (stderr, " Port");
        fprintf (stderr, " Unreachable;");
      }
      {
        char icmp_type_s[24];
        if (icmp_type == 0)       snprintf (icmp_type_s, sizeof(icmp_type_s), "Echo Reply");
        else if (icmp_type == 3)  snprintf (icmp_type_s, sizeof(icmp_type_s), "Dest Unreachable");
        else if (icmp_type == 8)  snprintf (icmp_type_s, sizeof(icmp_type_s), "Echo Req");
        else if (icmp_type == 11) snprintf (icmp_type_s, sizeof(icmp_type_s), "Time Exceeded");
        else                      snprintf (icmp_type_s, sizeof(icmp_type_s), "Type %u", (unsigned)icmp_type);
        snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "ICMP (%u->%u) %s", src24, dst24, icmp_type_s);
      }
      //see: https://en.wikipedia.org/wiki/Internet_Control_Message_Protocol
      //look at attached message, if present
      if (len >= 48 && input[28] == 0x45) //if another chained IPv4 header and/or message
      {
        fprintf (stderr, "\n ------------Attached Message-------------");
        decode_ip_pdu(opts, state, (uint16_t)(len - 28), input + 28);
        return;
      }
    }

  }

  else if (prot == 0x11 && len < 28) //Truncated UDP
  {
    fprintf (stderr, "\n UDP Protocol; Truncated (%uB);", (unsigned)len);
    snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "UDP (%u->%u) Truncated", src24, dst24);
  }
  else if (prot == 0x11) //UDP
  {
    uint16_t udp_len = (input[24] << 8) | input[25]; //This UDP Length information element is the length in bytes of this user datagram including this header and the application data (no IP header)
    uint16_t udp_chk = (input[26] << 8) | input[27];
    fprintf (stderr, "\n UDP Protocol; Datagram Len: %d; UDP Checksum: %04X; ", udp_len, udp_chk);

    uint16_t udp_payload_len = 0;
    if (len > 28)
    {
      udp_payload_len = (uint16_t)(len - 28);
      if (udp_len >= 8 && (uint16_t)(udp_len - 8) < udp_payload_len)
        udp_payload_len = (uint16_t)(udp_len - 8);
    }

    //if dst port and src prt don't match, then make it so
    if (port2 != port1) port1 = port2;

    if (port1 == 231 && port2 == 231)
    {
      fprintf (stderr, "Cellocator;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "Cellocator (%u->%u)", src24, dst24);
      if (len > 28)
        decode_cellocator(opts, state, input+28, len-28);
    }
    else if (port1 == 4001 && port2 == 4001)
    {
      fprintf (stderr, "LRRP;");
      if (!dmr_lrrp (opts, state, udp_payload_len, src24, dst24, input+28))
        skip_ev = 1;
      if (state->event_history_s != NULL)
        state->event_history_s[slot].Event_History_Items[0].color_pair = 4; //Remus, add this line to a decode to change its line color
    }
    else if (port1 == 4004 && port2 == 4004)
    {
      fprintf (stderr, "XCMP;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "XCMP (%u->%u)", src24, dst24);
      if (state->event_history_s != NULL)
        state->event_history_s[slot].Event_History_Items[0].color_pair = 4; //Remus, add this line to a decode to change its line color
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
    }
    else if (port1 == 4005 && port2 == 4005)
    {
      fprintf (stderr, "ARS;");
      if (!dmr_ars (opts, state, udp_payload_len, src24, dst24, input+28))
        skip_ev = 1;
    }
    else if (port1 == 4007 && port2 == 4007)
    {
      int tms_len = (input[28] << 8) | input[29];
      fprintf (stderr, " TMS ");
      fprintf (stderr, "Len: %d; ", tms_len);

      //loosely based on information found here: https://github.com/OK-DMR/ok-dmrlib/blob/master/okdmr/dmrlib/motorola/text_messaging_service.py
      //look at header and any optional values (simplified version)
      int tms_ptr = 30;
      uint8_t tms_hdr = input[tms_ptr++]; //first header
      uint8_t tms_ack = (tms_hdr >> 0) & 0xF;
      if (opts->payload == 1)
        fprintf (stderr, "HDR: %02X; ", tms_hdr);

      //optional address len and address value
      uint8_t tms_adl = input[tms_ptr++];
      if (tms_adl != 0)
      {
        //the encoding seems to start at the adl (len) byte, but does not include it
        //so, to get the decoder to work, we well go back one byte and zero it out
        tms_ptr--; //back up one position
        input[tms_ptr] = 0;
        fprintf (stderr, "Address Len: %d; Address: ", tms_adl);
        utf16_to_text(state, 1, tms_adl-4, input+tms_ptr); //addresses seem to have an extra .4 value on end (4 octets)
        input[tms_ptr] = tms_adl; //restore this byte
        tms_ptr += tms_adl; //the len value seems to include the len byte
        tms_ptr += 1; //advance the ptr back to negate the negation
        fprintf (stderr, "; ");
      }

      //any additional headers (don't care)
      uint8_t tms_more = input[tms_ptr] >> 7;
      while(tms_more)
      {
        uint8_t tms_b1 = input[tms_ptr++];
        uint8_t tms_b2 = input[tms_ptr];
        if (opts->payload == 1)
          fprintf (stderr, "B1: %02X; B2: %02X; ", tms_b1, tms_b2);
        tms_more = tms_b1 >> 7;
        if (tms_more) tms_ptr++;
      }

      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "TMS (%u->%u)", src24, dst24);
      if (tms_ack == 0)
      {
        //sanity check, see if the ptr is odd (start always seems to be an odd value)
        if (!tms_ptr%1) tms_ptr++;

        //sanity check on tms_len at this point (fix offset for below)
        if (tms_len > 31)
          tms_len -= (tms_ptr - 31);

        //the first utf16 char seems to be encoded as XXYY where XX is not part of the
        //encoding for the character, so zero that byte out and restore it later
        tms_ptr -= 2; //back up two positions
        uint8_t temp = input[tms_ptr];
        input[tms_ptr] = 0;

        //debug
        if (opts->payload == 1)
          fprintf (stderr, "Ptr: %d; Len: %d;", tms_ptr, tms_len);
        fprintf (stderr, "\n Text: ");
        utf16_to_text(state, 1, tms_len, input+tms_ptr);

        input[tms_ptr] = temp; //restore byte
        tms_ptr += 2;
      }
      else
      {
        snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "TMS Ack (%u->%u)", src24, dst24);
        fprintf (stderr, "Acknowledgment;");
      }
    }
    else if (port1 == 4008 || port2 == 4008)
    {
      fprintf (stderr, "Telemetry;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "Telemetry (%u->%u)", src24, dst24);
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
    }
    else if (port1 == 4009 || port2 == 4009)
    {
      fprintf (stderr, "OTAP;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "OTAP (%u->%u) UDP %u->%u", src24, dst24, port1, port2);
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
    }
    else if (port1 == 4012 || port2 == 4012)
    {
      fprintf (stderr, "Battery Management;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "Batt. Man. (%u->%u)", src24, dst24);
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
    }
    else if (port1 == 4013 || port2 == 4013)
    {
      fprintf (stderr, "Job Ticket Server;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "JTS (%u->%u)", src24, dst24);
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
    }
    else if (port1 == 4069 || port2 == 4069)
    {
      //https://trbonet.com/kb/how-to-configure-dt500-and-mobile-radio-to-work-with-scada-sensors/
      fprintf (stderr, "TRBOnet SCADA;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "SCADA (%u->%u)", src24, dst24);
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
    }
    //ETSI specific -- unknown entry value, assuming +28
    else if (port1 == 5016 && port2 == 5016)
    {
      //sanity check
      if (len > 29)
        len -= 29;

      fprintf (stderr, "ETSI TMS;");
      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "ETSI TMS (%u->%u)", src24, dst24);
      utf16_to_text(state, 1, len, input+28);
    }
    //Vertex Standard TMS Port
    else if (port1 == 5007 && port2 == 5007)
    {

      fprintf (stderr, "VTX STD TMS; ");

      int tmslen = input[28];

      //+29, get 8 bytes for unknown "header" information
      //unknown elements 0002000000000000, could include type (utf-16, utf-8, is07?)
      //the sample has a len of 14 utf-16 chars, corresponding to the found 0x0E value
      if (opts->payload == 1)
      {
        fprintf (stderr, "Len: %03d; ", tmslen);
        fprintf (stderr, "??: ");
        for (int i = 0; i < 8; i++)
          fprintf (stderr, "%02X", input[i+29]);
        fprintf (stderr, "; Text: ");
      }

      snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "VTX TMS (%u->%u)", src24, dst24);
      utf16_to_text(state, 1, tmslen*2, input+37);
    }
    else if (port1 == 5017 && port2 == 5017)
    {
      if (udp_payload_len > 0)
      {
        uint8_t bits[127*12*8]; memset(bits, 0, sizeof(bits));
        uint16_t lip_len = (udp_payload_len > 127*12) ? (127*12) : udp_payload_len;
        unpack_byte_array_into_bit_array(input+28, bits, lip_len*sizeof(uint8_t));
        char saved_gps[2000]; saved_gps[0] = '\0';
        char lip_gps[256]; lip_gps[0] = '\0';
        if (state->event_history_s != NULL)
        {
          snprintf (saved_gps, sizeof(saved_gps), "%.1999s", state->event_history_s[slot].Event_History_Items[0].gps_s);
          state->event_history_s[slot].Event_History_Items[0].gps_s[0] = '\0';
        }
        lip_protocol_decoder(opts, state, bits);
        if (state->event_history_s != NULL)
        {
          const char * gs = state->event_history_s[slot].Event_History_Items[0].gps_s;
          if (gs[0] != '\0' && strncmp (gs, "BUMBLEBEETUNA", 13) != 0)
            snprintf (lip_gps, sizeof(lip_gps), "%.255s", gs);
          snprintf (state->event_history_s[slot].Event_History_Items[0].gps_s,
                    sizeof(state->event_history_s[slot].Event_History_Items[0].gps_s), "%.1999s", saved_gps);
        }
        if (lip_gps[0] != '\0')
          snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "LIP (%u->%u) %.200s", src24, dst24, lip_gps);
        else
          skip_ev = 1;
      }
      else
        skip_ev = 1;
    }
    //known P25 Ports
    else if (port1 == 9361 && port2 == 9361)
    {
      sprintf (state->dmr_lrrp_gps[slot], "P25 Atlas SRC(IP): %d.%d.%d.%d; DST(IP): %d.%d.%d.%d; ",
               input[12], input[13], input[14], input[15], input[16], input[17], input[18], input[19]);
      fprintf (stderr, "Atlas Data Registration Server;"); //EF Johnson Atlas
    }
    else if (port1 == 49198 && port2 == 49198)
    {
      sprintf (state->dmr_lrrp_gps[slot], "P25 Tier 2 LOCN SRC(IP): %d.%d.%d.%d; DST(IP): %d.%d.%d.%d; ",
               input[12], input[13], input[14], input[15], input[16], input[17], input[18], input[19]);
      fprintf (stderr, "P25 Tier 2 Location Service;"); //LRRP
      dmr_lrrp (opts, state, udp_payload_len, src24, dst24, input+28); //same offsets as DMR variety (unknown)
    }
    else if (port1 == 49199 && port2 == 49199)
    {
      sprintf (state->dmr_lrrp_gps[slot], "P25 Inter-KMF Interface SRC(IP): %d.%d.%d.%d; DST(IP): %d.%d.%d.%d; ",
               input[12], input[13], input[14], input[15], input[16], input[17], input[18], input[19]);
      fprintf (stderr, "P25 Inter-KMF Interface;");
    }
    else if (port1 == 64414 && port2 == 64414)
    {
      sprintf (state->dmr_lrrp_gps[slot], "OTAR SRC(IP): %d.%d.%d.%d; DST(IP): %d.%d.%d.%d; ",
               input[12], input[13], input[14], input[15], input[16], input[17], input[18], input[19]);
      fprintf (stderr, "P25 OTAR;");
      p25_decode_otar(opts, state, input+28, len-28); //needs the +2 offset as well here?
    }
    else
    {
      skip_ev = 1;
      fprintf (stderr, "Unknown UDP Port;");
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("UDP Payload", input + 28, udp_payload_len);
      // if (len > 28) //default catch all (debug only)
      //   utf8_to_text(state, 0, len-28, input+28);
      // else utf8_to_text(state, 0, len, input+28);
    }

  }

  else
  {
    skip_ev = 1;
    fprintf(stderr, "Unknown IP Protocol: %02X;", prot);
    uint16_t ip_hdr_len = (ihl >= 5) ? (uint16_t)(ihl * 4) : 20;
    uint16_t ip_payload_len = (len > ip_hdr_len) ? (uint16_t)(len - ip_hdr_len) : 0;
    if (tlen > ip_hdr_len && (uint16_t)(tlen - ip_hdr_len) < ip_payload_len)
      ip_payload_len = (uint16_t)(tlen - ip_hdr_len);
    if (!state->dmr_pdu_crc_err[slot & 1])
    {
      if (ip_payload_len > 0)
        dmr_log_hex ("IP Payload", input + ip_hdr_len, ip_payload_len);
      else if (len > 0)
        dmr_log_hex ("IP Payload", input, len);
    }
    // if (len > 28) //default catch all (debug only)
    //   utf8_to_text(state, 0, len-28, input+28);
    // else utf8_to_text(state, 0, len, input+28);
  }

  if (state->dmr_last_gps_s[slot][0] != '\0')
  {
    char lrrp_ev[64];
    snprintf (lrrp_ev, sizeof(lrrp_ev), "LRRP GPS Fix (%u->%u)", src24, dst24);
    watchdog_event_datacall (opts, state, src24, dst24, lrrp_ev, slot);
    if (state->event_history_s != NULL)
      snprintf (state->event_history_s[slot].Event_History_Items[0].gps_s,
                sizeof(state->event_history_s[slot].Event_History_Items[0].gps_s),
                "%s", state->dmr_last_gps_s[slot]);
    state->dmr_last_gps_s[slot][0] = '\0';
  }
  else if (!skip_ev && state->dmr_lrrp_gps[slot][0] != '\0')
    watchdog_event_datacall (opts, state, src24, dst24, state->dmr_lrrp_gps[slot], slot);

}

int dmr_ars (dsd_opts * opts, dsd_state * state, uint16_t len, uint32_t source, uint32_t dest, uint8_t * DMR_PDU)
{
  UNUSED(opts);
  if (state == NULL || DMR_PDU == NULL || len == 0)
    return 0;
  if (len < 3)
  {
    if (!state->dmr_pdu_crc_err[state->currentslot & 1])
      dmr_log_hex ("ARS Payload", DMR_PDU, len);
    return 0;
  }

  uint8_t slot = state->currentslot & 1;
  if (!source) source = (uint32_t)state->dmr_lrrp_source[slot];
  if (!dest)   dest   = (uint32_t)state->dmr_lrrp_target[slot];

  uint16_t ars_len = (uint16_t)((DMR_PDU[0] << 8) | DMR_PDU[1]);
  if (ars_len > (uint16_t)(len - 2))
    ars_len = (uint16_t)(len - 2);
  if (ars_len == 0)
  {
    if (!state->dmr_pdu_crc_err[slot])
      dmr_log_hex ("ARS Payload", DMR_PDU, len);
    return 0;
  }

  uint16_t end = (uint16_t)(2 + ars_len);
  uint8_t hdr0 = DMR_PDU[2];
  uint8_t more_hdr = (hdr0 >> 7) & 0x01;
  uint8_t pdu_type = hdr0 & 0x0F;

  char detail[256];
  char nc_str[256];
  char id_str[64];
  char uid_str[64];
  detail[0]  = '\0';
  nc_str[0]  = '\0';
  id_str[0]  = '\0';
  uid_str[0] = '\0';

  uint8_t refresh_raw = 0;
  uint16_t refresh_min = 0;
  int has_refresh = 0;

  if (pdu_type == 0xF)
  {
    if (more_hdr && ars_len >= 2)
    {
      has_refresh = 1;
      refresh_raw = DMR_PDU[3] & 0x7F;
      refresh_min = (uint16_t)refresh_raw * 30;
      if (refresh_raw == 0)
        snprintf (detail, sizeof(detail), "Registration Ack; Refresh: Disabled;");
      else if ((refresh_min % 60) == 0)
        snprintf (detail, sizeof(detail), "Registration Ack; Refresh: %um (%uh);", refresh_min, refresh_min / 60);
      else
        snprintf (detail, sizeof(detail), "Registration Ack; Refresh: %um;", refresh_min);
    }
    else
      snprintf (detail, sizeof(detail), "Ack;");
  }
  else
  {
    switch (pdu_type)
    {
      case 0x0: snprintf (detail, sizeof(detail), "Device Registration;");   break;
      case 0x1: snprintf (detail, sizeof(detail), "Device Deregistration;"); break;
      case 0x2: snprintf (detail, sizeof(detail), "User Registration;");     break;
      case 0x3: snprintf (detail, sizeof(detail), "User Deregistration;");   break;
      case 0x4: snprintf (detail, sizeof(detail), "Query Device;");          break;
      case 0x5: snprintf (detail, sizeof(detail), "Query User;");            break;
      default:  snprintf (detail, sizeof(detail), "Type 0x%02X;", hdr0);     break;
    }
  }

  uint16_t pos = 2;
  while (pos < end && (DMR_PDU[pos] & 0x80))
    pos++;
  if (pos < end)
    pos++;
  uint16_t hdr_end = pos;

  int parsed_id = 0;
  if ((pdu_type == 0x0 || pdu_type == 0x2) && pos < end)
  {
    uint8_t id_len = DMR_PDU[pos++];
    if (id_len > 0 && (uint32_t)pos + id_len <= end)
    {
      int ok = 1;
      for (uint8_t k = 0; k < id_len; k++)
      {
        if (DMR_PDU[pos + k] < 0x20 || DMR_PDU[pos + k] >= 0x7F)
        {
          ok = 0;
          break;
        }
      }
      if (ok)
      {
        uint8_t cpy = (id_len < sizeof(id_str)) ? id_len : (uint8_t)(sizeof(id_str) - 1);
        memcpy(id_str, DMR_PDU + pos, cpy);
        id_str[cpy] = '\0';
        size_t off = strlen(detail);
        if (off < sizeof(detail))
          snprintf (detail + off, sizeof(detail) - off,
                    (pdu_type == 0x0) ? " Device ID: %s;" : " User ID: %s;", id_str);
        parsed_id = 1;
      }
      pos = (uint16_t)(pos + id_len);
    }
    else if (id_len > 0)
      pos = end;

    if (pdu_type == 0x0 && pos < end)
    {
      uint8_t uid_len = DMR_PDU[pos++];
      if (uid_len > 0 && (uint32_t)pos + uid_len <= end)
      {
        int ok = 1;
        for (uint8_t k = 0; k < uid_len; k++)
        {
          if (DMR_PDU[pos + k] < 0x20 || DMR_PDU[pos + k] >= 0x7F)
          {
            ok = 0;
            break;
          }
        }
        if (ok)
        {
          uint8_t cpy = (uid_len < sizeof(uid_str)) ? uid_len : (uint8_t)(sizeof(uid_str) - 1);
          memcpy(uid_str, DMR_PDU + pos, cpy);
          uid_str[cpy] = '\0';
          size_t off = strlen(detail);
          if (off < sizeof(detail))
            snprintf (detail + off, sizeof(detail) - off, " User ID: %s;", uid_str);
        }
      }
    }
  }

  if (pdu_type == 0xF)
  {
    if (has_refresh)
    {
      if (refresh_raw == 0)
        snprintf (nc_str, sizeof(nc_str), "ARS Reg Ack (%u->%u) Off", source, dest);
      else if ((refresh_min % 60) == 0)
        snprintf (nc_str, sizeof(nc_str), "ARS Reg Ack (%u->%u) %uh", source, dest, refresh_min / 60);
      else
        snprintf (nc_str, sizeof(nc_str), "ARS Reg Ack (%u->%u) %um", source, dest, refresh_min);
    }
    else
      snprintf (nc_str, sizeof(nc_str), "ARS Ack (%u->%u)", source, dest);
  }
  else if (pdu_type == 0x0)
  {
    size_t ncoff = (size_t)snprintf (nc_str, sizeof(nc_str), "ARS Dev Reg (%u->%u)", source, dest);
    if (id_str[0] != '\0' && ncoff < sizeof(nc_str))
    {
      char src_buf[16];
      snprintf (src_buf, sizeof(src_buf), "%u", source);
      if (strcmp(id_str, src_buf) != 0)
        ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, " %s", id_str);
    }
    if (uid_str[0] != '\0' && ncoff < sizeof(nc_str))
      snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, " User:%s", uid_str);
  }
  else if (pdu_type == 0x1)
  {
    snprintf (nc_str, sizeof(nc_str), "ARS Dev Dereg (%u->%u)", source, dest);
  }
  else if (pdu_type == 0x2)
  {
    size_t ncoff = (size_t)snprintf (nc_str, sizeof(nc_str), "ARS User Reg (%u->%u)", source, dest);
    if (id_str[0] != '\0' && ncoff < sizeof(nc_str))
      snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, " %s", id_str);
  }
  else if (pdu_type == 0x3)
    snprintf (nc_str, sizeof(nc_str), "ARS User Dereg (%u->%u)", source, dest);
  else if (pdu_type == 0x4)
    snprintf (nc_str, sizeof(nc_str), "ARS Query Dev (%u->%u)", source, dest);
  else if (pdu_type == 0x5)
    snprintf (nc_str, sizeof(nc_str), "ARS Query User (%u->%u)", source, dest);
  else
    nc_str[0] = '\0';

  if (nc_str[0] != '\0')
    snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "%s", nc_str);

  char log_line[320];
  snprintf (log_line, sizeof(log_line), "ARS SRC: %u; DST: %u; %s", source, dest, detail);
  fprintf (stderr, "%s", KYEL);
  fprintf (stderr, "\n %s", log_line);
  if (pdu_type > 0x5 && pdu_type != 0xF && !state->dmr_pdu_crc_err[slot])
    dmr_log_hex ("ARS Payload", DMR_PDU, len);
  fprintf (stderr, "%s", KNRM);

  if (!parsed_id && (pdu_type == 0x0 || pdu_type == 0x2) && hdr_end < end)
    utf8_to_text(state, 0, (uint16_t)(end - hdr_end), DMR_PDU + hdr_end);

  return (pdu_type == 0xF || pdu_type == 0x1 || pdu_type == 0x3) ? 1 : 0;
}

static int64_t lrrp_days_from_civil (int y, int m, int d)
{
  y -= (m <= 2);
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  int64_t yoe = (int64_t)y - era * 400;
  int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

static void lrrp_civil_from_days (int64_t z, uint16_t * y, uint16_t * m, uint16_t * d)
{
  z += 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  int64_t doe = z - era * 146097;
  int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int64_t yr  = yoe + era * 400;
  int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int64_t mp  = (5 * doy + 2) / 153;
  int64_t dd  = doy - (153 * mp + 2) / 5 + 1;
  int64_t mm  = mp + (mp < 10 ? 3 : -9);
  yr += (mm <= 2);
  *y = (uint16_t)yr;
  *m = (uint16_t)mm;
  *d = (uint16_t)dd;
}

static void lrrp_fix_gps_rollover (uint16_t * year, uint16_t * month, uint16_t * day,
                                   uint16_t hour, uint16_t minute, uint16_t second)
{
  if (*year < 1980 || *month < 1 || *month > 12 || *day < 1 || *day > 31 ||
      hour > 23 || minute > 59 || second > 59)
    return;

  int64_t now_s = (int64_t)time(NULL);
  int64_t days  = lrrp_days_from_civil((int)*year, (int)*month, (int)*day);
  int64_t pkt_s = days * 86400LL + (int64_t)hour * 3600LL + (int64_t)minute * 60LL + (int64_t)second;
  const int64_t wnro_days = 1024LL * 7LL; // 7168 days (1024 GPS weeks)
  const int64_t wnro_s    = wnro_days * 86400LL;
  const int64_t window_s  = 7LL * 86400LL; // only correct if shifted date lands within +/-7 days of now

  // Check up to 2 rollovers (covers 2019 and 2038 rollovers without touching archived recordings)
  for (int k = 1; k <= 2; k++)
  {
    int64_t shifted = pkt_s + (int64_t)k * wnro_s;
    int64_t diff = shifted - now_s;
    if (diff < 0) diff = -diff;
    if (diff <= window_s)
    {
      lrrp_civil_from_days(days + (int64_t)k * wnro_days, year, month, day);
      return;
    }
  }
}

static int lrrp_utc_to_local (int year, int month, int day,
                              int hour, int minute, int second,
                              char * out_date, size_t date_sz,
                              char * out_time, size_t time_sz)
{
  if (year < 1970 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59)
    return 0;

  int64_t epoch_s = lrrp_days_from_civil(year, month, day) * 86400LL +
                    (int64_t)hour * 3600LL + (int64_t)minute * 60LL + (int64_t)second;
  time_t t = (time_t)epoch_s;
  struct tm * lt = localtime(&t);
  if (lt == NULL)
    return 0;

  snprintf (out_date, date_sz, "%04d/%02d/%02d", lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday);
  snprintf (out_time, time_sz, "%02d:%02d:%02d", lt->tm_hour, lt->tm_min, lt->tm_sec);
  return 1;
}

static int lrrp_read_uintvar (const uint8_t * buf, uint16_t end, uint16_t * idx, uint32_t * out)
{
  uint32_t val = 0;
  for (int k = 0; k < 5; k++)
  {
    if (*idx >= end)
      return 0;
    uint8_t b = buf[(*idx)++];
    val = (val << 7) | (b & 0x7F);
    if ((b & 0x80) == 0)
    {
      *out = val;
      return 1;
    }
  }
  return 0;
}

static int lrrp_read_sintvar (const uint8_t * buf, uint16_t end, uint16_t * idx, int * out_sign, uint32_t * out_mag)
{
  if (*idx >= end)
    return 0;
  uint8_t b = buf[(*idx)++];
  int sign = (b & 0x40) ? -1 : 1;
  uint32_t mag = b & 0x3F;
  if ((b & 0x80) == 0)
  {
    *out_sign = sign;
    *out_mag = mag;
    return 1;
  }
  for (int k = 0; k < 4; k++)
  {
    if (*idx >= end)
      return 0;
    b = buf[(*idx)++];
    mag = (mag << 7) | (b & 0x7F);
    if ((b & 0x80) == 0)
    {
      *out_sign = sign;
      *out_mag = mag;
      return 1;
    }
  }
  return 0;
}

static int lrrp_read_frac_uintvar (const uint8_t * buf, uint16_t end, uint16_t * idx, double * out_frac)
{
  uint32_t fval = 0;
  double fdiv = 1.0;
  for (int k = 0; k < 4; k++)
  {
    if (*idx >= end)
      return 0;
    uint8_t b = buf[(*idx)++];
    fval = (fval << 7) | (b & 0x7F);
    fdiv *= 128.0;
    if ((b & 0x80) == 0)
    {
      *out_frac = (double)fval / fdiv;
      return 1;
    }
  }
  return 0;
}

static int lrrp_read_ufloatvar (const uint8_t * buf, uint16_t end, uint16_t * idx, double * out)
{
  uint32_t ipart = 0;
  double frac = 0.0;
  if (!lrrp_read_uintvar (buf, end, idx, &ipart))
    return 0;
  if (!lrrp_read_frac_uintvar (buf, end, idx, &frac))
    return 0;
  *out = (double)ipart + frac;
  return 1;
}

static int lrrp_read_sfloatvar (const uint8_t * buf, uint16_t end, uint16_t * idx, double * out)
{
  int sign = 1;
  uint32_t mag = 0;
  double frac = 0.0;
  if (!lrrp_read_sintvar (buf, end, idx, &sign, &mag))
    return 0;
  if (!lrrp_read_frac_uintvar (buf, end, idx, &frac))
    return 0;
  double val = (double)mag + frac;
  *out = (val == 0.0) ? 0.0 : ((double)sign * val);
  return 1;
}

//The contents of this function are mostly trial and error
int dmr_lrrp (dsd_opts * opts, dsd_state * state, uint16_t len, uint32_t source, uint32_t dest, uint8_t * DMR_PDU)
{
  if (state == NULL)
    return 0;

  int lrrp_ok = 0;
  uint16_t message_len = 0;
  uint8_t slot = state->currentslot & 1;
  state->dmr_last_gps_s[slot][0] = '\0';

  if (len < 2 || DMR_PDU == NULL)
    return 0;
  uint8_t lrrp_confidence = 0; //variable to increment based on number of tokens found, the more, the higher the confidence level
  uint8_t lrrp_type = DMR_PDU[0];
  uint8_t is_request = 0;
  uint8_t is_response = 0;
  const char * type_name = NULL;

  //source/dest and ports (this is grabbed in the IP decoding phase)
  if (source != 0) lrrp_confidence++;
  if (dest   != 0) lrrp_confidence++;

  uint16_t pos = 1;
  uint32_t mlen_u32 = 0;
  if (lrrp_read_uintvar(DMR_PDU, len, &pos, &mlen_u32))
    message_len = (mlen_u32 > len) ? len : (uint16_t)mlen_u32;
  uint16_t body_start = pos;
  uint16_t body_end = (body_start + message_len <= len) ? (uint16_t)(body_start + message_len) : len;

  switch (lrrp_type)
  {
    case 0x05: type_name = "Immediate Location Request";  is_request = 1;  lrrp_confidence++; break;
    case 0x09: type_name = "Triggered Location Start";    is_request = 1;  lrrp_confidence++; break;
    case 0x0F: type_name = "Triggered Location Stop";     is_request = 1;  lrrp_confidence++; break;
    case 0x14: type_name = "Protocol Version Request";    is_request = 1;  lrrp_confidence++; break;
    case 0x07: type_name = "Immediate Location Response"; is_response = 1; lrrp_confidence++; break;
    case 0x0B: type_name = "Triggered Start Response";    is_response = 1; lrrp_confidence++; break;
    case 0x0D: type_name = "Triggered Location Report";   is_response = 1; lrrp_confidence++; break;
    case 0x11: type_name = "Triggered Stop Response";     is_response = 1; lrrp_confidence++; break;
    case 0x15: type_name = "Protocol Version Response";   is_response = 1; lrrp_confidence++; break;
    default:   break;
  }

  //request fields
  uint32_t req_id = 0;
  uint8_t  has_req_id = 0;
  char     req_id_hex[36];
  req_id_hex[0] = '\0';
  uint8_t  req_oneshot = 0;
  uint8_t  req_periodic = 0;
  uint32_t req_interval = 0;
  uint8_t  has_req_interval = 0;
  uint32_t req_distance = 0;
  uint8_t  has_req_distance = 0;
  uint32_t req_trigger_cond = 0;
  uint8_t  has_req_trigger_cond = 0;
  uint32_t req_proto_ver = 0;
  uint8_t  has_req_proto_ver = 0;
  uint8_t  req_time = 0;
  uint8_t  req_acc = 0;
  uint8_t  req_alt = 0;
  uint8_t  req_dir = 0;
  uint8_t  req_spd = 0;
  uint8_t  has_unk_req_tok = 0;
  uint32_t resp_result = 0;
  uint8_t  has_resp_result = 0;

  //time
  uint16_t year = 0;
  uint16_t month = 0;
  uint16_t day = 0;
  uint16_t hour = 0;
  uint16_t minute = 0;
  uint16_t second = 0;

  //lat-long-radius-alt
  uint32_t lat = 0;
  uint32_t lon = 0;
  uint8_t  lat_set = 0;
  double   rad = 0.0;
  uint8_t  rad_set = 0;
  double   alt = 0.0;
  uint8_t  alt_set = 0;
  double   alt_acc = 0.0;
  uint8_t  alt_acc_set = 0;
  double lat_unit = (double)180/(double)4294967295;
  double lon_unit = (double)360/(double)4294967295;
  double lat_fin = 0.0; //calculated values
  double lon_fin = 0.0; //calculated values
  int lat_sign = 1; //positive 1, or negative 1
  int lon_sign = 1; //positive 1, or negative 1

  double  velocity = 0.0;
  uint8_t vel_set = 0;
  double  v_velocity = 0.0;
  uint8_t v_vel_set = 0;

  //track, direction, degrees
  uint16_t degrees = 0;
  uint8_t deg_set = 0;

  char deg_glyph[4];
  sprintf (deg_glyph, "%s", "°");

  //debug passed LRRP message
  // fprintf (stderr, "\n LRRP (Debug): ");
  // for (uint16_t i = 0; i < len; i++)
  //   fprintf (stderr, "%02X ", DMR_PDU[i]);

  if (is_request && message_len > 0)
  {
    uint16_t rpos = body_start;
    while (rpos < body_end)
    {
      uint8_t token = DMR_PDU[rpos++];
      if (token == 0x22)
      {
        if (rpos >= body_end) break;
        uint8_t id_len = DMR_PDU[rpos++];
        if ((uint32_t)rpos + id_len > body_end) break;
        if (id_len >= 1 && id_len <= 4)
        {
          req_id = 0;
          for (uint8_t k = 0; k < id_len; k++)
            req_id = (req_id << 8) | DMR_PDU[rpos + k];
          has_req_id = 1;
        }
        else if (id_len > 4)
        {
          size_t off = 0;
          uint8_t show = (id_len > 16) ? 16 : id_len;
          for (uint8_t k = 0; k < show && off + 2 < sizeof(req_id_hex); k++)
            off += (size_t)snprintf(req_id_hex + off, sizeof(req_id_hex) - off, "%02X", DMR_PDU[rpos + k]);
          has_req_id = 2;
        }
        rpos = (uint16_t)(rpos + id_len);
      }
      else if (token == 0x23)
      {
        if (rpos >= body_end) break;
        req_id = DMR_PDU[rpos++];
        has_req_id = 1;
      }
      else if (token == 0x33) req_oneshot = 1;
      else if (token == 0x34) req_periodic = 1;
      else if (token == 0x31) { if (!lrrp_read_uintvar(DMR_PDU, body_end, &rpos, &req_interval)) break; has_req_interval = 1; }
      else if (token == 0x78) { if (!lrrp_read_uintvar(DMR_PDU, body_end, &rpos, &req_distance)) break; has_req_distance = 1; }
      else if (token == 0x4A) { if (!lrrp_read_uintvar(DMR_PDU, body_end, &rpos, &req_trigger_cond)) break; has_req_trigger_cond = 1; }
      else if (token == 0x36) { if (!lrrp_read_uintvar(DMR_PDU, body_end, &rpos, &req_proto_ver)) break; has_req_proto_ver = 1; }
      else if (token == 0x51) { req_acc = 1; req_time = 1; }
      else if (token == 0x52) req_time = 1;
      else if (token == 0x54) req_alt = 1;
      else if (token == 0x57) req_dir = 1;
      else if (token == 0x62) req_spd = 1;
      else { has_unk_req_tok = 1; break; }
    }
  }
  else if (is_response && message_len > 0)
  {
    //start looking for tokens
    uint16_t rpos = body_start;
    while (rpos < body_end)
    {
      uint8_t token = DMR_PDU[rpos++];
      switch (token)
      {
        case 0x22: //long request-id
          if (rpos < body_end)
          {
            uint8_t id_len = DMR_PDU[rpos++];
            if ((uint32_t)rpos + id_len <= body_end)
            {
              if (id_len >= 1 && id_len <= 4)
              {
                req_id = 0;
                for (uint8_t k = 0; k < id_len; k++)
                  req_id = (req_id << 8) | DMR_PDU[rpos + k];
                has_req_id = 1;
              }
              else if (id_len > 4)
              {
                size_t off = 0;
                uint8_t show = (id_len > 16) ? 16 : id_len;
                for (uint8_t k = 0; k < show && off + 2 < sizeof(req_id_hex); k++)
                  off += (size_t)snprintf(req_id_hex + off, sizeof(req_id_hex) - off, "%02X", DMR_PDU[rpos + k]);
                has_req_id = 2;
              }
              rpos = (uint16_t)(rpos + id_len);
            }
            else
              rpos = body_end;
          }
          break;
        case 0x23: //short request-id
          if (rpos < body_end)
          {
            req_id = DMR_PDU[rpos++];
            has_req_id = 1;
          }
          break;
        case 0x37: //result-code
        case 0x39: //result-code
        {
          uint32_t rv = 0;
          if (!lrrp_read_uintvar (DMR_PDU, body_end, &rpos, &rv))
          {
            rpos = body_end;
            break;
          }
          if (!has_resp_result)
          {
            resp_result = rv;
            has_resp_result = 1;
            lrrp_confidence++;
          }
          break;
        }
        case 0x34: //Time
        case 0x35: //Time
          if ((uint32_t)rpos + 5 <= body_end)
          {
            uint16_t t_year   = (DMR_PDU[rpos + 0] << 6) + (DMR_PDU[rpos + 1] >> 2);
            uint16_t t_month  = ((DMR_PDU[rpos + 1] & 0x3) << 2) + ((DMR_PDU[rpos + 2] & 0xC0) >> 6);
            uint16_t t_day    = ((DMR_PDU[rpos + 2] & 0x30) >> 1) + ((DMR_PDU[rpos + 2] & 0x0E) >> 1);
            uint16_t t_hour   = ((DMR_PDU[rpos + 2] & 0x01) << 4) + ((DMR_PDU[rpos + 3] & 0xF0) >> 4);
            uint16_t t_minute = ((DMR_PDU[rpos + 3] & 0x0F) << 2) + ((DMR_PDU[rpos + 4] & 0xC0) >> 6);
            uint16_t t_second = (DMR_PDU[rpos + 4] & 0x3F);
            rpos = (uint16_t)(rpos + 5);
            if (year == 0)
            {
              //sanity check & GPS 1024-week rollover correction
              if (t_year >= 1999 && t_year <= 2099 &&
                  t_month >= 1 && t_month <= 12 &&
                  t_day >= 1 && t_day <= 31 &&
                  t_hour <= 23 && t_minute <= 59 && t_second <= 59)
              {
                year = t_year;
                month = t_month;
                day = t_day;
                hour = t_hour;
                minute = t_minute;
                second = t_second;
                lrrp_fix_gps_rollover (&year, &month, &day, hour, minute, second);
                lrrp_confidence++;
              }
            }
          }
          else
            rpos = body_end;
          break;
        case 0x36: //protocol-version
        {
          uint32_t pv = 0;
          if (!lrrp_read_uintvar (DMR_PDU, body_end, &rpos, &pv))
            rpos = body_end;
          break;
        }
        case 0x66: //Point2D
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x51: //Circle2D
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            double r_val = 0.0;
            if (!lrrp_read_ufloatvar (DMR_PDU, body_end, &rpos, &r_val))
            {
              rpos = body_end;
              break;
            }
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              rad = r_val;
              rad_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x53: //Circle3DWhole
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            uint32_t r_val = 0, a_mag = 0, aa_val = 0;
            int a_sign = 1;
            if (!lrrp_read_uintvar (DMR_PDU, body_end, &rpos, &r_val) ||
                !lrrp_read_sintvar (DMR_PDU, body_end, &rpos, &a_sign, &a_mag) ||
                !lrrp_read_uintvar (DMR_PDU, body_end, &rpos, &aa_val))
            {
              rpos = body_end;
              break;
            }
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              rad = (double)r_val;
              rad_set = 1;
              alt = (a_mag == 0) ? 0.0 : ((double)a_sign * (double)a_mag);
              alt_set = 1;
              alt_acc = (double)aa_val;
              alt_acc_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x54: //Circle3D
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            double r_val = 0.0, a_val = 0.0;
            if (!lrrp_read_ufloatvar (DMR_PDU, body_end, &rpos, &r_val) ||
                !lrrp_read_sfloatvar (DMR_PDU, body_end, &rpos, &a_val))
            {
              rpos = body_end;
              break;
            }
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              rad = r_val;
              rad_set = 1;
              alt = a_val;
              alt_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x55: //Circle3DAccuracy
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            double r_val = 0.0, a_val = 0.0, aa_val = 0.0;
            if (!lrrp_read_ufloatvar (DMR_PDU, body_end, &rpos, &r_val) ||
                !lrrp_read_sfloatvar (DMR_PDU, body_end, &rpos, &a_val) ||
                !lrrp_read_ufloatvar (DMR_PDU, body_end, &rpos, &aa_val))
            {
              rpos = body_end;
              break;
            }
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              rad = r_val;
              rad_set = 1;
              alt = a_val;
              alt_set = 1;
              alt_acc = aa_val;
              alt_acc_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x69: //Point3D
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            double a_val = 0.0;
            if (!lrrp_read_sfloatvar (DMR_PDU, body_end, &rpos, &a_val))
            {
              rpos = body_end;
              break;
            }
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              alt = a_val;
              alt_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x6A: //Point3DAccuracy
          if ((uint32_t)rpos + 8 <= body_end)
          {
            uint32_t p_lat = (((uint32_t)DMR_PDU[rpos + 0] << 24) | ((uint32_t)DMR_PDU[rpos + 1] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 2] << 8)  | DMR_PDU[rpos + 3]);
            uint32_t p_lon = (((uint32_t)DMR_PDU[rpos + 4] << 24) | ((uint32_t)DMR_PDU[rpos + 5] << 16) |
                              ((uint32_t)DMR_PDU[rpos + 6] << 8)  | DMR_PDU[rpos + 7]);
            rpos = (uint16_t)(rpos + 8);
            double a_val = 0.0, aa_val = 0.0;
            if (!lrrp_read_sfloatvar (DMR_PDU, body_end, &rpos, &a_val) ||
                !lrrp_read_ufloatvar (DMR_PDU, body_end, &rpos, &aa_val))
            {
              rpos = body_end;
              break;
            }
            if (!lat_set && (p_lat != 0 || p_lon != 0))
            {
              lat = p_lat;
              lon = p_lon;
              lat_set = 1;
              alt = a_val;
              alt_set = 1;
              alt_acc = aa_val;
              alt_acc_set = 1;
              lrrp_confidence++;
            }
          }
          else
            rpos = body_end;
          break;
        case 0x6C: //speed-hor
        {
          double spd = 0.0;
          if (!lrrp_read_ufloatvar (DMR_PDU, body_end, &rpos, &spd))
          {
            rpos = body_end;
            break;
          }
          if (!vel_set)
          {
            velocity = spd;
            vel_set = 1;
            lrrp_confidence++;
          }
          break;
        }
        case 0x70: //speed-vert
        {
          double vspd = 0.0;
          if (!lrrp_read_sfloatvar (DMR_PDU, body_end, &rpos, &vspd))
          {
            rpos = body_end;
            break;
          }
          if (!v_vel_set)
          {
            v_velocity = vspd;
            v_vel_set = 1;
            lrrp_confidence++;
          }
          break;
        }
        case 0x56: //direction-hor
          if (rpos < body_end)
          {
            uint8_t d = DMR_PDU[rpos++];
            if (!deg_set)
            {
              degrees = (uint16_t)d * 2;
              deg_set = 1;
              lrrp_confidence++;
            }
          }
          break;

        //unknown tokens
        default:
          //do nothing
          break;
      }
    }
  }

  if (message_len > 0)
  {
    fprintf (stderr, "%s", KYEL);

    if (lrrp_confidence >= 3) //minimal of src, dst, and message len indicator
    {

      if (year)
      {
        fprintf (stderr, "\n");
        fprintf (stderr, " Time:");
        fprintf (stderr, " %04d.%02d.%02d %02d:%02d:%02d", year, month, day, hour, minute, second);

      }

      if (lat_set)
      {
        fprintf (stderr, "\n");
        //need to check these new calcs for accuracy accross the globe, both lat and lon

        //two's compliment-ish testing on these bytes
        if (lat & 0x80000000) //8
        {
          lat = lat & 0x7FFFFFFF;
          lat_sign = -1;
          // lat = 0x80000000 - lat; //not sure why this doesn't work here like it does on lon, extra bit?
        }
        if (lon & 0x80000000)
        {
          lon = lon & 0x7FFFFFFF;
          lon_sign = -1;
          lon = 0x80000000 - lon;
        }

        lat_fin = (double)lat * lat_unit * lat_sign;
        lon_fin = (double)lon * lon_unit * lon_sign;

        fprintf (stderr, " Lat: %.5lf", lat_fin);
        fprintf (stderr, " Lon: %.5lf", lon_fin);
        fprintf (stderr, " (%.5lf, %.5lf)", lat_fin , lon_fin);

      }

      if (rad_set)
      {
        fprintf (stderr, "\n");
        fprintf (stderr, " Radius: %.1lfm", rad);
      }
      if (alt_set)
      {
        fprintf (stderr, "\n");
        if (alt_acc_set)
          fprintf (stderr, " Altitude: %.1lfm (+/-%.1lfm)", alt, alt_acc);
        else
          fprintf (stderr, " Altitude: %.1lfm", alt);
      }
      if (vel_set)
      {
        fprintf (stderr, "\n");
        fprintf (stderr, " Speed: %.0lf mph", velocity * 2.236936);
      }
      if (v_vel_set)
      {
        fprintf (stderr, "\n");
        fprintf (stderr, " Vert Speed: %+.2lf m/s", v_velocity);
      }

      if (deg_set)
      {
        fprintf (stderr, "\n");
        fprintf (stderr, " Track: %d%s", degrees, deg_glyph);
      }

      char fix_date[16], fix_time[16];
      int has_fix_time = (lat_set && year != 0 &&
                          lrrp_utc_to_local ((int)year, (int)month, (int)day,
                                             (int)hour, (int)minute, (int)second,
                                             fix_date, sizeof(fix_date),
                                             fix_time, sizeof(fix_time)));

      //write to LRRP file, if a lat/lon is present
      if (opts->lrrp_file_output == 1 && lat_set && !state->dmr_pdu_crc_err[slot & 1])
      {
        char * timestr  = has_fix_time ? NULL : getTimeC();
        char * datestr  = has_fix_time ? NULL : getDateS();

        //open file by name that is supplied in the ncurses terminal, or cli
        FILE * pFile; //file pointer
        pFile = fopen (opts->lrrp_out_file, "a");

        if (pFile != NULL)
        {
          //write GPS fix timestamp converted to local time (fallback to receive time)
          if (has_fix_time)
            fprintf (pFile, "%s\t%s\t", fix_date, fix_time);
          else
            fprintf (pFile, "%s\t%s\t", datestr, timestr);

          //write data header source if not available in lrrp data
          if (!source) fprintf (pFile, "%08lld\t", state->dmr_lrrp_source[state->currentslot]); //source address from data header
          if (source) fprintf (pFile, "%08d\t", source); //add source form decoded audio if available, else its from the header

          fprintf (pFile, "%.5lf\t%.5lf", lat_fin, lon_fin);
          if (vel_set && deg_set)
            fprintf (pFile, "\t%.3lf\t%d", (velocity * 3.6), degrees);
          else if (vel_set)
            fprintf (pFile, "\t%.3lf", (velocity * 3.6));
          else if (deg_set)
            fprintf (pFile, "\t0.000\t%d", degrees);

          fprintf (pFile, "\n");
          fclose (pFile);
        }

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

      //save to string for ncurses & log
      if (!source) source = (uint32_t)state->dmr_lrrp_source[state->currentslot];
      char velstr[24];
      char degstr[24];
      char lrrpstr[384];
      char nc_str[256];
      uint8_t is_unk_fmt = 0;
      lrrpstr[0] = '\0';
      nc_str[0]  = '\0';
      velstr[0]  = '\0';
      degstr[0]  = '\0';
      if (lat_set)
      {
        snprintf (lrrpstr, sizeof(lrrpstr), "LRRP SRC: %u; (%lf, %lf)", source, lat_fin, lon_fin);
        size_t ncoff = (size_t)snprintf (nc_str, sizeof(nc_str), "LRRP GPS (RID %u) %.5lf, %.5lf", source, lat_fin, lon_fin);
        if (deg_set && ncoff < sizeof(nc_str))
          ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, " %u%s", degrees, deg_glyph);
        if (vel_set && ncoff < sizeof(nc_str))
          snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, " %.0lf mph", velocity * 2.236936);

        size_t goff = (size_t)snprintf (state->dmr_last_gps_s[slot], sizeof(state->dmr_last_gps_s[slot]),
                                        "%.5lf, %.5lf", lat_fin, lon_fin);
        if (deg_set && goff < sizeof(state->dmr_last_gps_s[slot]))
          goff += (size_t)snprintf (state->dmr_last_gps_s[slot] + goff, sizeof(state->dmr_last_gps_s[slot]) - goff,
                                    "  Track: %u%s", degrees, deg_glyph);
        if (vel_set && goff < sizeof(state->dmr_last_gps_s[slot]))
          goff += (size_t)snprintf (state->dmr_last_gps_s[slot] + goff, sizeof(state->dmr_last_gps_s[slot]) - goff,
                                    "  %.0lf mph", velocity * 2.236936);
        if (has_fix_time && goff < sizeof(state->dmr_last_gps_s[slot]))
          snprintf (state->dmr_last_gps_s[slot] + goff, sizeof(state->dmr_last_gps_s[slot]) - goff,
                    "  %s", fix_time);
        else if (year && goff < sizeof(state->dmr_last_gps_s[slot]))
          snprintf (state->dmr_last_gps_s[slot] + goff, sizeof(state->dmr_last_gps_s[slot]) - goff,
                    "  %02u:%02u:%02u", hour, minute, second);
      }
      else if (is_request)
      {
        size_t off = (size_t)snprintf (lrrpstr, sizeof(lrrpstr), "LRRP SRC: %u; DST: %u; %s;", source, dest, type_name ? type_name : "Request");
        if (has_req_id == 1 && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Req ID: %u;", req_id);
        else if (has_req_id == 2 && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Req ID: %s;", req_id_hex);
        if (req_periodic && has_req_interval && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Periodic: %us;", req_interval);
        else if (req_periodic && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Periodic;");
        else if (has_req_interval && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Interval: %us;", req_interval);
        if (has_req_distance && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Distance: %um;", req_distance);
        if (req_oneshot && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " One-Shot;");
        if (has_req_trigger_cond && off < sizeof(lrrpstr))
        {
          if (req_trigger_cond == 2)
            off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Trigger: Emergency;");
          else
            off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Trigger: %u;", req_trigger_cond);
        }
        if (has_req_proto_ver && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Ver: %u;", req_proto_ver);
        if ((req_time || req_acc || req_alt || req_dir || req_spd) && off < sizeof(lrrpstr))
        {
          int first = 1;
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Fields:");
          if (req_time && off < sizeof(lrrpstr)) { off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, "%s Time", first ? "" : ","); first = 0; }
          if (req_acc  && off < sizeof(lrrpstr)) { off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, "%s Accuracy", first ? "" : ","); first = 0; }
          if (req_alt  && off < sizeof(lrrpstr)) { off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, "%s Altitude", first ? "" : ","); first = 0; }
          if (req_dir  && off < sizeof(lrrpstr)) { off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, "%s Direction", first ? "" : ","); first = 0; }
          if (req_spd  && off < sizeof(lrrpstr)) { off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, "%s Speed", first ? "" : ","); }
          if (off < sizeof(lrrpstr))
            snprintf (lrrpstr + off, sizeof(lrrpstr) - off, ";");
        }

        const char * short_req = "Req";
        if      (lrrp_type == 0x05) short_req = "Imm Req";
        else if (lrrp_type == 0x09) short_req = "Start";
        else if (lrrp_type == 0x0F) short_req = "Stop";
        else if (lrrp_type == 0x14) short_req = "Ver Req";
        size_t ncoff = (size_t)snprintf (nc_str, sizeof(nc_str), "LRRP %s (%u->%u)", short_req, source, dest);
        int has_parens = (req_periodic || has_req_interval || has_req_distance || req_oneshot ||
                          has_req_trigger_cond || req_time || req_acc || req_alt || req_dir || req_spd);
        if (has_parens && ncoff < sizeof(nc_str))
        {
          int pfirst = 1;
          ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, " ");
          if (has_req_interval && ncoff < sizeof(nc_str))
          {
            ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%s%us", pfirst ? "" : ", ", req_interval);
            pfirst = 0;
          }
          else if (req_periodic && ncoff < sizeof(nc_str))
          {
            ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sPeriodic", pfirst ? "" : ", ");
            pfirst = 0;
          }
          if (has_req_distance && ncoff < sizeof(nc_str))
          {
            ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%s%um", pfirst ? "" : ", ", req_distance);
            pfirst = 0;
          }
          if (req_oneshot && ncoff < sizeof(nc_str))
          {
            ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sOne-Shot", pfirst ? "" : ", ");
            pfirst = 0;
          }
          if (has_req_trigger_cond && ncoff < sizeof(nc_str))
          {
            if (req_trigger_cond == 2)
              ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sEmergency", pfirst ? "" : ", ");
            else
              ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sTrig %u", pfirst ? "" : ", ", req_trigger_cond);
            pfirst = 0;
          }
          if ((req_time || req_acc || req_alt || req_dir || req_spd) && ncoff < sizeof(nc_str))
          {
            int ffirst = 1;
            ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%s", pfirst ? "" : ", ");
            if (req_time && ncoff < sizeof(nc_str)) { ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sTime", ffirst ? "" : "/"); ffirst = 0; }
            if (req_acc  && ncoff < sizeof(nc_str)) { ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sAcc",  ffirst ? "" : "/"); ffirst = 0; }
            if (req_alt  && ncoff < sizeof(nc_str)) { ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sAlt",  ffirst ? "" : "/"); ffirst = 0; }
            if (req_dir  && ncoff < sizeof(nc_str)) { ncoff += (size_t)snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sDir",  ffirst ? "" : "/"); ffirst = 0; }
            if (req_spd  && ncoff < sizeof(nc_str)) { snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, "%sSpd",  ffirst ? "" : "/"); }
          }
        }
      }
      else if (is_response)
      {
        size_t off = (size_t)snprintf (lrrpstr, sizeof(lrrpstr), "LRRP SRC: %u; DST: %u; %s;", source, dest, type_name ? type_name : "Response");
        if (has_req_id == 1 && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Req ID: %u;", req_id);
        else if (has_req_id == 2 && off < sizeof(lrrpstr))
          off += (size_t)snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Req ID: %s;", req_id_hex);
        if (has_resp_result && off < sizeof(lrrpstr))
        {
          if (resp_result == 0x00)
            snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Result: Success;");
          else if (resp_result == 0x0A)
            snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Result: Invalid Command;");
          else if (resp_result == 0x10)
            snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Result: No GPS Fix;");
          else if (resp_result == 0x16)
            snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Result: Duplicate Request;");
          else
            snprintf (lrrpstr + off, sizeof(lrrpstr) - off, " Result: 0x%02X;", resp_result);
        }

        const char * short_resp = "Resp";
        if      (lrrp_type == 0x07) short_resp = "Imm Resp";
        else if (lrrp_type == 0x0B) short_resp = "Start Resp";
        else if (lrrp_type == 0x0D) short_resp = "Report";
        else if (lrrp_type == 0x11) short_resp = "Stop Resp";
        else if (lrrp_type == 0x15) short_resp = "Ver Resp";
        size_t ncoff = (size_t)snprintf (nc_str, sizeof(nc_str), "LRRP %s (%u->%u)", short_resp, source, dest);
        if (has_resp_result)
        {
          char res_short[32];
          if      (resp_result == 0x00) snprintf (res_short, sizeof(res_short), "Success");
          else if (resp_result == 0x0A) snprintf (res_short, sizeof(res_short), "Invalid Cmd");
          else if (resp_result == 0x10) snprintf (res_short, sizeof(res_short), "No GPS Fix");
          else if (resp_result == 0x16) snprintf (res_short, sizeof(res_short), "Dup Req");
          else                          snprintf (res_short, sizeof(res_short), "Error");
          if (ncoff < sizeof(nc_str))
            snprintf (nc_str + ncoff, sizeof(nc_str) - ncoff, ": %s", res_short);
        }
      }
      else
      {
        is_unk_fmt = 1;
        snprintf (lrrpstr, sizeof(lrrpstr), "LRRP SRC: %u; Unknown Format %02X; TGT: %u;", source, lrrp_type, dest);
        nc_str[0] = '\0';
      }
      if (vel_set) snprintf (velstr, sizeof(velstr), " %.0lf mph", velocity * 2.236936);
      if (deg_set) snprintf (degstr, sizeof(degstr), " %d%s  ", degrees, deg_glyph);
      if (!is_unk_fmt && nc_str[0] != '\0')
      {
        snprintf (state->dmr_lrrp_gps[slot], sizeof(state->dmr_lrrp_gps[slot]), "%s", nc_str);
        lrrp_ok = 1;
      }

      if (!lat_set)
      {
        fprintf (stderr, "\n %s%s%s", lrrpstr, velstr, degstr);
        if ((is_unk_fmt || has_unk_req_tok) && !state->dmr_pdu_crc_err[slot & 1])
          dmr_log_hex ("LRRP Payload", DMR_PDU, len);
      }


    }
    else
    {
      char lrrpstr[128];
      snprintf (lrrpstr, sizeof(lrrpstr), "LRRP SRC: %u; Unknown Format %02X; TGT: %u;", source, lrrp_type, dest);
      fprintf (stderr, "\n %s", lrrpstr);
      if (!state->dmr_pdu_crc_err[slot & 1])
        dmr_log_hex ("LRRP Payload", DMR_PDU, len);
    }

  }

  else
  {
    char lrrpstr[128];
    snprintf (lrrpstr, sizeof(lrrpstr), "LRRP SRC: %u; Unknown Format %02X; TGT: %u;", source, lrrp_type, dest);
    fprintf (stderr, "\n %s", lrrpstr);
    if (!state->dmr_pdu_crc_err[slot & 1])
      dmr_log_hex ("LRRP Payload", DMR_PDU, len);
  }

  fprintf (stderr, "%s", KNRM);
  return lrrp_ok;

}

int dmr_locn (dsd_opts * opts, dsd_state * state, uint16_t len, uint8_t * DMR_PDU)
{

  uint8_t slot = state->currentslot;
  uint32_t source = (uint32_t)state->dmr_lrrp_source[slot];
  int locn_ok = 0;

  //flags if certain data type is present
  uint8_t time = 0;
  uint8_t lat  = 0;
  uint8_t lon  = 0;

  //date-time variables
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
  uint8_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;

  //lat and lon variables
  uint16_t lat_deg = 0;
  uint16_t lat_min = 0;
  uint16_t lat_sec = 0;

  uint16_t lon_deg = 0;
  uint16_t lon_min = 0;
  uint16_t lon_sec = 0;

  char deg_glyph[4];
  sprintf (deg_glyph, "%s", "°");

  //more strings...
  char locnstr[50];
  char latstr[75];
  char lonstr[75];
  sprintf (locnstr, "%s", "");
  sprintf (latstr,  "%s", "");
  sprintf (lonstr,  "%s", "");

  int lat_sign = 1; //positive 1 or negative 1
  int lon_sign = 1; //positive 1 or negative 1

  //start looking for specific bytes corresponding to 'letters' A (time), NSEW (ordinal directions), etc
  for (uint16_t i = 0; i < len; i++)
  {
    switch(DMR_PDU[i]){
      case 0x41: //A -- time and date
        time   = 1;
        hour   = ((DMR_PDU[i+1] - 0x30) << 4) | (DMR_PDU[i+2] - 0x30);
        minute = ((DMR_PDU[i+3] - 0x30) << 4) | (DMR_PDU[i+4] - 0x30);
        second = ((DMR_PDU[i+5] - 0x30) << 4) | (DMR_PDU[i+6] - 0x30);
        //think this is in day, mon, year format
        day   = ((DMR_PDU[i+7] -  0x30) << 4) | (DMR_PDU[i+8] - 0x30);
        month = ((DMR_PDU[i+9] -  0x30) << 4) | (DMR_PDU[i+10] - 0x30);
        year  = ((DMR_PDU[i+11] - 0x30) << 4) | (DMR_PDU[i+12] - 0x30);
        i += 12;
        break;

      case 0x53: //S -- South
        lat_sign = -1;
      case 0x4E: //N -- North
        lat     = 1;
        lat_deg = ((DMR_PDU[i+1] - 0x30) << 4) | (DMR_PDU[i+2] - 0x30);
        lat_min = ((DMR_PDU[i+3] - 0x30) << 4) | (DMR_PDU[i+4] - 0x30);
        lat_sec = ((DMR_PDU[i+6] - 0x30) << 12) | ((DMR_PDU[i+7] - 0x30) << 8) | ((DMR_PDU[i+8] - 0x30) << 4) | ((DMR_PDU[i+9] - 0x30) << 0);
        i += 8;
        break;

      case 0x57: //W -- West
        lon_sign = -1;
      case 0x45: //E -- East
        lon     = 1;
        lon_deg = ((DMR_PDU[i+1] - 0x30) << 8) | ((DMR_PDU[i+2] - 0x30) << 4) | ((DMR_PDU[i+3] - 0x30) << 0);
        lon_min = ((DMR_PDU[i+4] - 0x30) << 4) | (DMR_PDU[i+5] - 0x30);
        lon_sec = ((DMR_PDU[i+7] - 0x30) << 12) | ((DMR_PDU[i+8] - 0x30) << 8) | ((DMR_PDU[i+9] - 0x30) << 4) | ((DMR_PDU[i+10] - 0x30) << 0);
        i += 8;
        break;

      default:
        //do nothing
        break;

    } //end switch

  } //for i

  if (lat && lon)
  {
    //convert dd.MMmmmm to decimal format
    double latitude  = 0.0f;
    double longitude = 0.0f;

    //convert hex string chars representing decimal values to integers
    lat_deg = convert_hex_to_dec (lat_deg);
    lat_min = convert_hex_to_dec (lat_min);
    lat_sec = convert_hex_to_dec (lat_sec);

    lon_deg = convert_hex_to_dec (lon_deg);
    lon_min = convert_hex_to_dec (lon_min);
    lon_sec = convert_hex_to_dec (lon_sec);

    //dd.MMmmmm to decimal formatting
    latitude  = (double)lat_sign * ( (double)lat_deg + ((double)lat_min / (double)60.0f) + ((double)lat_sec / (double)600000.0f));
    longitude = (double)lon_sign * ( (double)lon_deg + ((double)lon_min / (double)60.0f) + ((double)lon_sec / (double)600000.0f));

    const dsd_opts * fmt_opts = (strcmp(state->dmr_branding_sub, "Cap+ ") == 0 ||
                                 strcmp(state->dmr_branding_sub, "XPT ") == 0 ||
                                 state->dmr_rest_channel > 0) ? NULL : opts;
    char src_s[16];
    dmr_format_id(fmt_opts, source, src_s, sizeof(src_s), 0);
    fprintf (stderr, "%s", KYEL);
    fprintf (stderr, "\n NMEA / LOCN; Source: %s;", src_s);
    if (time) fprintf (stderr, " 20%02X/%02X/%02X %02X:%02X:%02X", year, month, day, hour, minute, second);
    fprintf (stderr, " (%.5lf%s, %.5lf%s);", latitude, deg_glyph, longitude, deg_glyph);

    //string manip for ncurses terminal display
    snprintf (locnstr, sizeof(locnstr), "NMEA LOCN (RID %s) ", src_s);
    sprintf (latstr, "(%.5lf%s, ", latitude, deg_glyph);
    sprintf (lonstr, "%.5lf%s)", longitude, deg_glyph);
    sprintf (state->dmr_lrrp_gps[slot], "%s%s%s", locnstr, latstr, lonstr);
    locn_ok = 1;

    //write to LRRP file
    if (opts->lrrp_file_output == 1 && !state->dmr_pdu_crc_err[slot & 1])
    {
      char fix_date[16], fix_time[16];
      int has_fix_time = 0;
      if (time &&
          (year >> 4) <= 9 && (year & 0x0F) <= 9 &&
          (month >> 4) <= 9 && (month & 0x0F) <= 9 &&
          (day >> 4) <= 9 && (day & 0x0F) <= 9 &&
          (hour >> 4) <= 9 && (hour & 0x0F) <= 9 &&
          (minute >> 4) <= 9 && (minute & 0x0F) <= 9 &&
          (second >> 4) <= 9 && (second & 0x0F) <= 9)
      {
        int ly  = 2000 + (int)((year >> 4) * 10 + (year & 0x0F));
        int lmo = (int)((month >> 4) * 10 + (month & 0x0F));
        int ld  = (int)((day >> 4) * 10 + (day & 0x0F));
        int lh  = (int)((hour >> 4) * 10 + (hour & 0x0F));
        int lmi = (int)((minute >> 4) * 10 + (minute & 0x0F));
        int ls  = (int)((second >> 4) * 10 + (second & 0x0F));
        has_fix_time = lrrp_utc_to_local (ly, lmo, ld, lh, lmi, ls,
                                          fix_date, sizeof(fix_date),
                                          fix_time, sizeof(fix_time));
      }

      char * datestr  = has_fix_time ? NULL : getDateS();
      char * timestr  = has_fix_time ? NULL : getTimeC();

      //open file by name that is supplied in the ncurses terminal, or cli
      FILE * pFile; //file pointer
      pFile = fopen (opts->lrrp_out_file, "a");

      if (pFile != NULL)
      {
        //write GPS fix timestamp converted to local time (fallback to receive time)
        if (has_fix_time)
          fprintf (pFile, "%s\t%s\t", fix_date, fix_time);
        else
          fprintf (pFile, "%s\t%s\t", datestr, timestr);

        //write data header source from data header
        fprintf (pFile, "%08lld\t", state->dmr_lrrp_source[state->currentslot]);

        fprintf (pFile, "%.5lf\t%.5lf\n", latitude, longitude);
        fclose (pFile);
      }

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

  }

  return locn_ok;

}