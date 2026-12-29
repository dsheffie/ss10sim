// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, David Sheffield
//
// Provenance: written clean-room from the SCSI-2 standard (ANSI X3.131-1994,
// working draft X3T9.2 Project 375D revision 10L) for the command set, sense data,
// INQUIRY / MODE SENSE / MODE SELECT layouts, the disk mode pages, and the
// CD-ROM READ TOC command; and from black-box runs of the previous
// implementation (its observable bytes: identity strings, geometry, page
// contents, check ordering) driven through scsi_oracle.cc.  No QEMU (or other
// emulator / OS driver) source was consulted.  See PROVENANCE.md.

#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include "scsi.hh"

/* Sense keys and additional sense codes, SCSI-2 8.2.14.3. */
enum : uint8_t {
  KEY_MEDIUM_ERROR = 0x03,
  KEY_ILLEGAL_REQUEST = 0x05,
  KEY_UNIT_ATTENTION = 0x06,
  KEY_DATA_PROTECT = 0x07,
};
enum : uint8_t {
  ASC_UNRECOVERED_READ = 0x11,
  ASC_INVALID_OPCODE = 0x20,
  ASC_LBA_OUT_OF_RANGE = 0x21,
  ASC_INVALID_FIELD_IN_CDB = 0x24,
  ASC_LUN_NOT_SUPPORTED = 0x25,
  ASC_WRITE_PROTECTED = 0x27,
  ASC_POWER_ON_RESET = 0x29,
  ASC_SAVING_NOT_SUPPORTED = 0x39,
};

static const uint32_t SENSE_LEN = 18;
static const uint32_t INQ_LEN = 36;

static inline uint32_t be16(const uint8_t *p) {
  return (static_cast<uint32_t>(p[0]) << 8) | p[1];
}
static inline uint32_t be24(const uint8_t *p) {
  return (static_cast<uint32_t>(p[0]) << 16) | (static_cast<uint32_t>(p[1]) << 8) | p[2];
}
static inline uint32_t be32(const uint8_t *p) {
  return (static_cast<uint32_t>(p[0]) << 24) | be24(p + 1);
}
static inline void put16(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v >> 8);
  p[1] = static_cast<uint8_t>(v);
}
static inline void put24(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v >> 16);
  put16(p + 1, v);
}
static inline void put32(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v >> 24);
  put24(p + 1, v);
}

/* Fixed-format sense data, SCSI-2 8.2.14: error code 0x70 (current
 * error), key in byte 2, additional length 10 (bytes 8..17), ASC/ASCQ in
 * bytes 12/13.  "No sense" is the same layout with a zero key. */
static void fill_sense(uint8_t *s, uint8_t key, uint8_t asc, uint8_t ascq) {
  memset(s, 0, SENSE_LEN);
  s[0] = 0x70;
  s[2] = key;
  s[7] = 0x0a;
  s[12] = asc;
  s[13] = ascq;
}

scsi_dev_t::scsi_dev_t(type_t t, const std::string &path) : t(t) {
  /* A CD-ROM is read-only media; a disk falls back to read-only when the
   * image can't be opened for writing, and then WRITE reports DATA PROTECT. */
  if(t == type_t::disk) {
    fd = open(path.c_str(), O_RDWR);
    writable = fd >= 0;
  }
  if(fd < 0) {
    fd = open(path.c_str(), O_RDONLY);
  }
  if(fd < 0) {
    fprintf(stderr, "scsi: cannot open '%s'\n", path.c_str());
    return;
  }
  struct stat st;
  if(fstat(fd, &st) == 0) {
    bytes = static_cast<uint64_t>(st.st_size);
  }
  bs = (t == type_t::cdrom) ? power_on_bs : 512;
  fill_sense(sense, 0, 0, 0);
  fprintf(stderr, "scsi: %s '%s': %llu %u-byte blocks%s\n",
          t == type_t::cdrom ? "cdrom" : "disk", path.c_str(),
          static_cast<unsigned long long>(nblocks()), bs,
          writable ? "" : " (read-only)");
}

scsi_dev_t::~scsi_dev_t() {
  if(fd >= 0) {
    close(fd);
  }
}

void scsi_dev_t::set_sense(uint8_t key, uint8_t asc, uint8_t ascq) {
  fill_sense(sense, key, asc, ascq);
}

/* CHECK CONDITION with no data phase; the sense is held for REQUEST SENSE
 * (SCSI-2 7.6 contingent allegiance, simplified: it persists until the
 * next REQUEST SENSE or the next error, not just the next command). */
int32_t scsi_dev_t::check(scsi_req_t &r, uint8_t key, uint8_t asc, uint8_t ascq) {
  set_sense(key, asc, ascq);
  r.status = 0x02;
  r.buf.clear();
  return 0;
}

/* Data in, truncated to the initiator's allocation length (SCSI-2 7.2.6:
 * the target ends the data phase at whichever is shorter, no error). */
int32_t scsi_dev_t::data_in(scsi_req_t &r, const uint8_t *p, uint32_t n, uint32_t alloc) {
  uint32_t len = n < alloc ? n : alloc;
  r.buf.assign(p, p + len);
  r.status = 0x00;
  return static_cast<int32_t>(len);
}

bool scsi_dev_t::read_blocks(uint64_t lba, uint32_t n, uint8_t *dst) {
  uint64_t len = static_cast<uint64_t>(n) * bs;
  ssize_t rc = pread(fd, dst, len, static_cast<off_t>(lba * bs));
  return rc == static_cast<ssize_t>(len);
}

bool scsi_dev_t::write_blocks(uint64_t lba, uint32_t n, const uint8_t *src) {
  uint64_t len = static_cast<uint64_t>(n) * bs;
  ssize_t rc = pwrite(fd, src, len, static_cast<off_t>(lba * bs));
  return rc == static_cast<ssize_t>(len);
}

/* Build one mode page into p and return its length, 0 if this device type
 * doesn't have it.  pc 0/2 (current/default) return the same values since
 * nothing is changeable except the reported-but-ignored caching WCE bit;
 * pc 1 returns the changeable mask (SCSI-2 8.2.10.2). */
uint32_t scsi_dev_t::mode_page(uint8_t page, uint8_t pc, uint8_t *p) {
  bool cd = t == type_t::cdrom;
  bool mask = pc == 1;
  /* The disk's geometry is synthesized as 16 heads x 63 sectors per track,
   * with the cylinder count clamped to [2, 16383]. */
  uint64_t cyl = nblocks() / (16 * 63);
  if(cyl < 2) {
    cyl = 2;
  }
  if(cyl > 16383) {
    cyl = 16383;
  }
  uint32_t c = static_cast<uint32_t>(cyl);
  switch(page)
    {
    case 0x01:
      /* Read-write error recovery, SCSI-2 9.3.3.6 / 14.3.3.3: AWRE set; the
       * CD-ROM reports a read retry count of 32. */
      memset(p, 0, 12);
      p[0] = 0x01;
      p[1] = 0x0a;
      if(mask) {
        p[2] = cd ? 0x80 : 0x00;
      }
      else {
        p[2] = 0x80;
        p[3] = cd ? 0x20 : 0x00;
      }
      return 12;
    case 0x04:
      /* Rigid disk geometry, SCSI-2 9.3.3.7: cylinders, heads, write
       * precompensation and reduced-write-current cylinders, step rate 200,
       * landing zone 0xffffff, 5400 rpm. */
      if(cd) {
        return 0;
      }
      memset(p, 0, 24);
      p[0] = 0x04;
      p[1] = 0x16;
      if(not mask) {
        put24(p + 2, c);
        p[5] = 16;
        put24(p + 6, c);
        put24(p + 9, c);
        put16(p + 12, 200);
        put24(p + 14, 0xffffff);
        put16(p + 20, 5400);
      }
      return 24;
    case 0x05:
      /* Flexible disk, SCSI-2 9.3.3.2: 5000 kbit/s, 16 heads, 63 sectors,
       * 512-byte sectors, cylinders, step rate 1, pulse width 1, head
       * settle 1, motor on/off delay 1, 5400 rpm. */
      if(cd) {
        return 0;
      }
      memset(p, 0, 32);
      p[0] = 0x05;
      p[1] = 0x1e;
      if(not mask) {
        put16(p + 2, 5000);
        p[4] = 16;
        p[5] = 63;
        put16(p + 6, 512);
        put16(p + 8, c);
        put16(p + 10, c);
        put16(p + 12, c);
        put16(p + 14, 1);
        p[16] = 1;
        put16(p + 17, 1);
        p[19] = 1;
        p[20] = 1;
        put16(p + 28, 5400);
      }
      return 32;
    case 0x08:
      /* Caching, SCSI-2 9.3.3.1: WCE set and reported changeable. */
      memset(p, 0, 20);
      p[0] = 0x08;
      p[1] = 0x12;
      p[2] = 0x04;
      return 20;
    case 0x0e:
      /* CD-ROM audio control, SCSI-2 14.3.3.1: all zero. */
      if(not cd) {
        return 0;
      }
      memset(p, 0, 16);
      p[0] = 0x0e;
      p[1] = 0x0e;
      return 16;
    case 0x2a: {
      /* CD capabilities and mechanical status (vendor-specific page 0x2a in
       * SCSI-2; the layout later standardized by MMC).  Fixed bytes. */
      if(not cd) {
        return 0;
      }
      static const uint8_t caps[22] = {
        0x2a, 0x14, 0x3b, 0x00, 0x7f, 0xff, 0x2d, 0x00, 0x22, 0x60, 0x00,
        0x02, 0x08, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x0b, 0x00
      };
      memset(p, 0, 22);
      if(mask) {
        p[0] = 0x2a;
        p[1] = 0x14;
      }
      else {
        memcpy(p, caps, 22);
      }
      return 22;
    }
    default:
      return 0;
    }
}

int32_t scsi_dev_t::send(uint32_t lun, const uint8_t *cdb, uint32_t len, scsi_req_t &r) {
  (void)len;  /* CDB fields are taken at their group's fixed offsets */
  const uint8_t op = cdb[0];
  const bool cd = t == type_t::cdrom;
  uint8_t tmp[256];

  /* Only LUN 0 exists.  SCSI-2 8.2.5: INQUIRY to an absent LUN still
   * succeeds with peripheral qualifier 3 / type 0x1f; REQUEST SENSE reports
   * LOGICAL UNIT NOT SUPPORTED without touching LUN 0's sense; everything
   * else fails with that sense. */
  if(lun != 0) {
    if(op == 0x12) {
      memset(tmp, 0, INQ_LEN);
      tmp[0] = 0x7f;
      tmp[4] = INQ_LEN - 5;
      return data_in(r, tmp, INQ_LEN, cdb[4]);
    }
    if(op == 0x03) {
      fill_sense(tmp, KEY_ILLEGAL_REQUEST, ASC_LUN_NOT_SUPPORTED, 0);
      return data_in(r, tmp, SENSE_LEN, cdb[4]);
    }
    return check(r, KEY_ILLEGAL_REQUEST, ASC_LUN_NOT_SUPPORTED, 0);
  }

  /* Pending power-on / reset unit attention (SCSI-2 7.9): INQUIRY, REQUEST
   * SENSE and REPORT LUNS pass through; any other command consumes it and
   * fails with UNIT ATTENTION / POWER ON, RESET. */
  if(unit_attention and op != 0x12 and op != 0x03 and op != 0xa0) {
    unit_attention = false;
    return check(r, KEY_UNIT_ATTENTION, ASC_POWER_ON_RESET, 0);
  }

  switch(op)
    {
    case 0x00:  /* TEST UNIT READY, SCSI-2 8.2.16 */
    case 0x01:  /* REZERO UNIT, 9.2.13 */
    case 0x04:  /* FORMAT UNIT, 9.2.1 (image is already "formatted") */
    case 0x0b:  /* SEEK(6), 9.2.15 */
    case 0x16:  /* RESERVE, 9.2.12 */
    case 0x17:  /* RELEASE, 9.2.11 */
    case 0x1b:  /* START STOP UNIT, 9.2.17 */
    case 0x1d:  /* SEND DIAGNOSTIC, 8.2.15 (self-test passes) */
    case 0x1e:  /* PREVENT ALLOW MEDIUM REMOVAL, 9.2.4 */
    case 0x2b:  /* SEEK(10), 9.2.15 */
    case 0x2f:  /* VERIFY, 9.2.19 */
    case 0x35:  /* SYNCHRONIZE CACHE, 9.2.18 */
      r.status = 0x00;
      return 0;
    case 0x03: {
      /* REQUEST SENSE, SCSI-2 8.2.14: a pending unit attention is reported
       * (and cleared) ahead of the held sense; either way the held sense
       * reverts to NO SENSE once delivered, even with allocation length 0. */
      if(unit_attention) {
        fill_sense(tmp, KEY_UNIT_ATTENTION, ASC_POWER_ON_RESET, 0);
        unit_attention = false;
      }
      else {
        memcpy(tmp, sense, SENSE_LEN);
      }
      set_sense(0, 0, 0);
      return data_in(r, tmp, SENSE_LEN, cdb[4]);
    }
    case 0x12: {
      /* INQUIRY, SCSI-2 8.2.5.1: standard data only (no vital
       * product data pages: EVPD, or a page code without EVPD, is an
       * invalid field).  ANSI version 2, response format 2, Sync. */
      if((cdb[1] & 0x01) or cdb[2] != 0) {
        return check(r, KEY_ILLEGAL_REQUEST, ASC_INVALID_FIELD_IN_CDB, 0);
      }
      memset(tmp, 0, INQ_LEN);
      tmp[0] = cd ? 0x05 : 0x00;
      tmp[1] = cd ? 0x80 : 0x00;  /* RMB: removable medium */
      tmp[2] = 0x02;
      tmp[3] = 0x02;
      tmp[4] = INQ_LEN - 5;
      tmp[7] = 0x10;
      memcpy(tmp + 8, "QEMU    ", 8);
      memcpy(tmp + 16, cd ? "QEMU CD-ROM     " : "QEMU HARDDISK   ", 16);
      memcpy(tmp + 32, "2.5+", 4);
      return data_in(r, tmp, INQ_LEN, cdb[4]);
    }
    case 0x25: {
      /* READ CAPACITY, SCSI-2 9.2.7: last LBA (saturating at 32 bits) and
       * block length; PMI / RelAdr are ignored. */
      uint64_t n = nblocks();
      uint64_t last = n ? n - 1 : 0;
      if(last > 0xffffffffULL) {
        last = 0xffffffffULL;
      }
      put32(tmp, static_cast<uint32_t>(last));
      put32(tmp + 4, bs);
      return data_in(r, tmp, 8, 8);
    }
    case 0x08:    /* READ(6), SCSI-2 9.2.5 */
    case 0x28:    /* READ(10), 9.2.6 */
    case 0x0a:    /* WRITE(6), 9.2.20 */
    case 0x2a: {  /* WRITE(10), 9.2.21 */
      bool is6 = op == 0x08 or op == 0x0a;
      bool wr = op == 0x0a or op == 0x2a;
      uint64_t lba;
      uint32_t n;
      if(is6) {
        /* 21-bit LBA; transfer length 0 means 256 blocks */
        lba = be24(cdb + 1) & 0x1fffff;
        n = cdb[4] ? cdb[4] : 256;
      }
      else {
        /* transfer length 0 is a legal no-op */
        lba = be32(cdb + 2);
        n = be16(cdb + 7);
      }
      if(wr and not writable) {
        return check(r, KEY_DATA_PROTECT, ASC_WRITE_PROTECTED, 0);
      }
      if(lba + n > nblocks()) {
        return check(r, KEY_ILLEGAL_REQUEST, ASC_LBA_OUT_OF_RANGE, 0);
      }
      r.status = 0x00;
      if(n == 0) {
        return 0;
      }
      r.buf.resize(static_cast<size_t>(n) * bs);
      if(wr) {
        r.is_write = true;
        r.wr_lba = lba;
        return -static_cast<int32_t>(r.buf.size());
      }
      if(not read_blocks(lba, n, r.buf.data())) {
        return check(r, KEY_MEDIUM_ERROR, ASC_UNRECOVERED_READ, 0);
      }
      return static_cast<int32_t>(r.buf.size());
    }
    case 0x15:    /* MODE SELECT(6), SCSI-2 8.2.8 */
    case 0x55: {  /* MODE SELECT(10), 8.2.9 */
      uint32_t plen = op == 0x55 ? be16(cdb + 7) : cdb[4];
      r.status = 0x00;
      if(plen == 0) {
        return 0;
      }
      r.buf.resize(plen);
      r.is_mode_select = true;
      r.ms10 = op == 0x55;
      return -static_cast<int32_t>(plen);
    }
    case 0x1a:    /* MODE SENSE(6), SCSI-2 8.2.10 */
    case 0x5a: {  /* MODE SENSE(10), 8.2.11 */
      bool ten = op == 0x5a;
      uint8_t pc = cdb[2] >> 6;
      uint8_t page = cdb[2] & 0x3f;
      uint32_t alloc = ten ? be16(cdb + 7) : cdb[4];
      if(pc == 3) {
        return check(r, KEY_ILLEGAL_REQUEST, ASC_SAVING_NOT_SUPPORTED, 0);
      }
      uint32_t hl = ten ? 8 : 4;
      uint32_t o = hl;
      memset(tmp, 0, sizeof(tmp));
      /* Device-specific parameter: WP for a read-only disk (9.3.3).
       * The CD-ROM reports 0 here. */
      if(not cd and not writable) {
        tmp[ten ? 3 : 2] = 0x80;
      }
      /* One short block descriptor (8.3.3) for a non-empty disk
       * unless DBD; a block count past 24 bits reads as 0 ("all remaining
       * blocks").  The CD-ROM never sends one. */
      if(not cd and not (cdb[1] & 0x08) and nblocks() > 0) {
        uint64_t n = nblocks();
        put24(tmp + o + 1, n > 0xffffff ? 0 : static_cast<uint32_t>(n));
        put24(tmp + o + 5, bs);
        o += 8;
      }
      uint32_t bdl = o - hl;
      if(ten) {
        put16(tmp + 6, bdl);
      }
      else {
        tmp[3] = static_cast<uint8_t>(bdl);
      }
      if(page == 0x3f) {
        static const uint8_t all[] = { 0x01, 0x04, 0x05, 0x08, 0x0e, 0x2a };
        for(uint8_t pg : all) {
          o += mode_page(pg, pc, tmp + o);
        }
      }
      else {
        uint32_t n = mode_page(page, pc, tmp + o);
        if(n == 0) {
          return check(r, KEY_ILLEGAL_REQUEST, ASC_INVALID_FIELD_IN_CDB, 0);
        }
        o += n;
      }
      /* mode data length excludes itself */
      if(ten) {
        put16(tmp, o - 2);
      }
      else {
        tmp[0] = static_cast<uint8_t>(o - 1);
      }
      return data_in(r, tmp, o, alloc);
    }
    case 0x37: {
      /* READ DEFECT DATA, SCSI-2 9.2.8: an empty list in whatever format
       * was asked for (the P/G/format bits are echoed back). */
      memset(tmp, 0, 4);
      tmp[1] = cdb[2] & 0x1f;
      return data_in(r, tmp, 4, be16(cdb + 7));
    }
    case 0xa0: {
      /* REPORT LUNS (SPC; not in SCSI-2): a single LUN 0 entry.  The
       * allocation length is not range-checked, only truncated to. */
      memset(tmp, 0, 16);
      tmp[3] = 8;
      return data_in(r, tmp, 16, be32(cdb + 6));
    }
    case 0x43: {
      /* READ TOC, SCSI-2 14.2.11: one data track (ADR 1, control 4) at LBA 0
       * plus the lead-out at the capacity.  Format comes from the old
       * vendor bits 7..6 of byte 9 when set, else from byte 2 (later MMC
       * format field): 0 = TOC, 1 = session info; the starting track is
       * not checked.  MSF addresses are offset by the 2 s (150 frame)
       * pregap and computed in 32 bits, minutes wrapping at a byte. */
      if(not cd) {
        break;
      }
      uint8_t fmt = cdb[9] >> 6;
      if(fmt == 0) {
        fmt = cdb[2] & 0x0f;
      }
      if(fmt > 1) {
        return check(r, KEY_ILLEGAL_REQUEST, ASC_INVALID_FIELD_IN_CDB, 0);
      }
      bool msf = (cdb[1] & 0x02) != 0;
      auto addr = [msf](uint8_t *p, uint32_t lba) {
        if(msf) {
          uint32_t f = lba + 150;
          p[0] = 0;
          p[1] = static_cast<uint8_t>(f / (75 * 60));
          p[2] = static_cast<uint8_t>((f / 75) % 60);
          p[3] = static_cast<uint8_t>(f % 75);
        }
        else {
          put32(p, lba);
        }
      };
      uint32_t n = fmt == 0 ? 20 : 12;
      memset(tmp, 0, n);
      put16(tmp, n - 2);
      tmp[2] = 1;  /* first track (format 0) / first session (format 1) */
      tmp[3] = 1;  /* last track / last session */
      tmp[5] = 0x14;
      tmp[6] = 1;
      addr(tmp + 8, 0);
      if(fmt == 0) {
        tmp[13] = 0x14;
        tmp[14] = 0xaa;
        addr(tmp + 16, static_cast<uint32_t>(nblocks()));
      }
      return data_in(r, tmp, n, be16(cdb + 7));
    }
    default:
      break;
    }
  fprintf(stderr, "scsi: unhandled CDB opcode 0x%x\n", op);
  return check(r, KEY_ILLEGAL_REQUEST, ASC_INVALID_OPCODE, 0);
}

/* The data-out phase of a WRITE or MODE SELECT is complete. */
void scsi_dev_t::finish_out(scsi_req_t &r) {
  r.status = 0x00;
  if(r.is_write) {
    if(not write_blocks(r.wr_lba, static_cast<uint32_t>(r.buf.size() / bs), r.buf.data())) {
      fprintf(stderr, "scsi: write failed at lba %llu\n", static_cast<unsigned long long>(r.wr_lba));
    }
    return;
  }
  if(not r.is_mode_select or t != type_t::cdrom) {
    return;
  }
  /* MODE SELECT, SCSI-2 8.2.8 / 8.3.3: only the first block descriptor's
   * block length is honoured, and only to switch a CD-ROM between 2048- and
   * 512-byte logical blocks (Sun's firmware-era 512-byte mode).  A
   * missing or short descriptor, any other length, and every page are
   * accepted and ignored. */
  uint32_t hl = r.ms10 ? 8 : 4;
  if(r.buf.size() < hl + 8) {
    return;
  }
  uint32_t bdl = r.ms10 ? be16(&r.buf[6]) : r.buf[3];
  if(bdl < 8) {
    return;
  }
  uint32_t blen = be24(&r.buf[hl + 5]);
  if(blen == 512 or blen == 2048) {
    bs = blen;
  }
}
