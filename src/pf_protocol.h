// Wire protocol of the Fobos SDR "agile" firmware (hw rev 2.x/3.x with the
// agile image, rev 4.x natively). Learned from RigExpert's libfobos-sdr-agile.
#ifndef PF_PROTOCOL_H
#define PF_PROTOCOL_H

#define PF_USB_VENDOR 0x16d0
#define PF_USB_PRODUCT 0x132e
#define PF_USB_BCD_AGILE 0x0101  // bcdDevice of the agile firmware
#define PF_USB_BCD_STOCK 0x0000  // stock firmware: a different protocol

#define PF_EP_BULK_IN 0x81

// Vendor requests (bRequest).
#define PF_REQ_RESET 0xE0    // OUT, no data: reboot the device
#define PF_REQ_COMMAND 0xE1  // OUT: wValue = command, wIndex or 8-byte payload = argument
#define PF_REQ_INFO 0xE8     // IN: wValue selects the string below

#define PF_INFO_HW_REVISION 0
#define PF_INFO_FW_VERSION 1
#define PF_INFO_FW_BUILD 2

// Commands (wValue of PF_REQ_COMMAND).
#define PF_CMD_OPEN 0x00
#define PF_CMD_CLOSE 0x01
#define PF_CMD_START 0x02          // wIndex = packs per transfer
#define PF_CMD_STOP 0x03
#define PF_CMD_SET_FREQUENCY 0x10  // payload: uint64 Hz
#define PF_CMD_SET_SAMPLE_RATE 0x11  // payload: uint64 Hz
#define PF_CMD_SET_BANDWIDTH 0x12    // payload: uint64 Hz
#define PF_CMD_SET_AUTO_BANDWIDTH 0x13  // payload: uint64 ratio * 1024
#define PF_CMD_SET_LNA 0x22        // wIndex = 0..3
#define PF_CMD_SET_VGA 0x23        // wIndex = 0..31

// The stream is made of packs of complex samples, two 16-bit words each. The
// pack size belongs to the firmware (PfFirmware.pack_samples). Packs leave the
// device in pairs, so a transfer always carries an even number of them.
#define PF_PACKS_PER_UNIT 2

// Each word holds a 14-bit unsigned ADC code; the two top bits of the first
// two words of a transfer are flags. The extended firmware also uses the top
// bits of the next words of every pack (pf_header.h).
#define PF_WORD_DATA_MASK 0x3FFF
#define PF_WORD_FLAG_IQ 0x8000     // set: word 0 is I; clear: word 1 is I
#define PF_WORD_FLAG_ORDER 0x4000  // set: the packs of every pair arrive second-first
#define PF_ADC_MIDSCALE 8192.0f

#endif
