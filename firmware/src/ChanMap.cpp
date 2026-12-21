// =============================================================================
//  ChanMap.cpp - see header.
// =============================================================================
#include "ChanMap.h"
#include <Preferences.h>
#include "DcEeprom.h"     // ESP32: NVS-backed, Teensy-compatible API

ChanMap Chan;

// EEPROM: parts @500, servo map @512-675. This sits clear of both.
static const int      CM_EE_ADDR  = 690;
// BUMPED when the defaults changed. A saved map silently wins over a new
// default otherwise - the exact trap the beier README documents costing
// them three settings that never reached the truck.
static const uint16_t CM_MAGIC    = 0xC4A2;

void ChanMap::setShift(uint8_t chan) {
    if (chan > 7) chan = CM_UNUSED;
    if (chan == _shift) return;
    _shift = chan;
    Preferences p; if (p.begin("rccal", false)) { p.putUChar("shift", _shift); p.end(); }
}

void ChanMap::begin() {
    { Preferences p; if (p.begin("rccal", true)) { _shift = p.getUChar("shift", CM_UNUSED); p.end(); }
      if (_shift > 7) _shift = CM_UNUSED; }
    uint16_t magic; EEPROM.get(CM_EE_ADDR, magic);
    if (magic != CM_MAGIC) return;                      // unwritten -> keep defaults
    uint8_t tmp[CM_N]; EEPROM.get(CM_EE_ADDR + 2, tmp);
    for (uint8_t i = 0; i < CM_N; i++)
        if (tmp[i] <= CM_UNUSED) _ch[i] = tmp[i];       // validate: never drive on garbage
    // 8-CHANNEL RADIOS (Mat 2026-12-16: "we only normally have 8ch"). A function
    // left on channel 9-16 reads whatever the receiver puts in the empty SBUS
    // slots - on an 8-channel Radiolink that is the bottom of the range, which
    // AUX reads as HAZARDS ON, forever. Anything up there becomes "not used".
    for (uint8_t i = 0; i < CM_N; i++)
        if (_ch[i] >= 8 && _ch[i] < CM_UNUSED) _ch[i] = CM_UNUSED;
}

void ChanMap::save() {
    EEPROM.put(CM_EE_ADDR, CM_MAGIC);
    EEPROM.put(CM_EE_ADDR + 2, _ch);
}

bool ChanMap::set(uint8_t fn, uint8_t chan) {
    if (fn >= CM_N || chan > CM_UNUSED) return false;   // 0-15 = a channel, CM_UNUSED = none
    _ch[fn] = chan;
    // No save() here: hSave commits once. This fired a full NVS blob write
    // on every channel dropdown the user touched.
    return true;
}
