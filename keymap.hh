/* SPDX-License-Identifier: BSD-3-Clause
 *
 * The key table below is taken from keycodemapdb's data/keymaps.csv
 * (https://gitlab.com/keycodemap/keycodemapdb, shipped with QEMU), which is
 * dual licensed GPL-2.0-or-later / BSD-3-Clause; it is used here under the
 * BSD-3-Clause terms.  Copyright (c) keycodemapdb's individual contributors;
 * the license text is in LICENSES/BSD-3-Clause-keycodemapdb.txt. */
#ifndef __KEYMAP_HH__
#define __KEYMAP_HH__

#include <cstdint>

/* USB HID usage (= SDL scancode) -> Sun Type 5 keycode, from qemu's
 * keycodemapdb (data/keymaps.csv, the "USB Keycodes" and "Sun KBD" columns);
 * 0 = no Sun key */
static const uint8_t usb_to_sun_tab[] = {
  0, 0, 0, 0, 0x4d, 0x68, 0x66, 0x4f, 0x38, 0x50, 0x51, 0x52,
  0x3d, 0x53, 0x54, 0x55, 0x6a, 0x69, 0x3e, 0x3f, 0x36, 0x39, 0x4e, 0x3a,
  0x3c, 0x67, 0x37, 0x65, 0x3b, 0x64, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23,
  0x24, 0x25, 0x26, 0x27, 0x59, 0x1d, 0x2b, 0x35, 0x79, 0x28, 0x29, 0x40,
  0x41, 0x58, 0x58, 0x56, 0x57, 0x2a, 0x6b, 0x6c, 0x6d, 0x77, 0x05, 0x06,
  0x08, 0x0a, 0x0c, 0x0e, 0x10, 0x11, 0x12, 0x07, 0x09, 0x0b, 0x16, 0x17,
  0x15, 0x2c, 0x34, 0x60, 0x42, 0x4a, 0x7b, 0x1c, 0x18, 0x1b, 0x14, 0x62,
  0x2e, 0x2f, 0x47, 0x7d, 0x5a, 0x70, 0x71, 0x72, 0x5b, 0x5c, 0x5d, 0x44,
  0x45, 0x46, 0x5e, 0x32, 0x7c, 0x43, 0, 0x2d, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0x48, 0x76, 0, 0x31,
  0x01, 0x03, 0x1a, 0x61, 0x33, 0x49, 0x5f, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0x4c, 0x63, 0x13, 0x78,
  0x4c, 0x6e, 0x0d, 0x7a, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0x01, 0x5f,
};

static inline uint8_t usb_to_sun(uint32_t usage) {
  return (usage < sizeof(usb_to_sun_tab)) ? usb_to_sun_tab[usage] : 0;
}

/* a typed ASCII character as a USB usage + whether it needs shift (US
 * layout); usage 0 = not typeable */
static inline uint32_t ascii_to_usb(char c, bool *shift) {
  static const char unshifted[] = "1234567890-=[]\\;'`,./";
  static const char shifted[]   = "!@#$%^&*()_+{}|:\"~<>?";
  static const uint8_t usage[]  = {0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
				   0x2d, 0x2e, 0x2f, 0x30, 0x31, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38};
  static_assert(sizeof(unshifted) == sizeof(usage) + 1 and sizeof(shifted) == sizeof(usage) + 1,
		"ascii_to_usb tables out of step");
  *shift = false;
  if(c >= 'a' and c <= 'z') {
    return 0x04 + (c - 'a');
  }
  if(c >= 'A' and c <= 'Z') {
    *shift = true;
    return 0x04 + (c - 'A');
  }
  switch(c)
    {
    case '\n': return 0x28;   /* return */
    case ' ':  return 0x2c;
    case '\t': return 0x2b;
    case 0x7f: return 0x2a;   /* backspace */
    case 0x1b: return 0x29;   /* escape */
    default:   break;
    }
  for(uint32_t i = 0; i < sizeof(usage); i++) {
    if(c == unshifted[i]) {
      return usage[i];
    }
    if(c == shifted[i]) {
      *shift = true;
      return usage[i];
    }
  }
  return 0;
}

#endif
