// =============================================================================
//  ChanMap.h - runtime RC channel assignment. The CH_* names in Config.h used to
//  BE the channel number, hardcoded at compile time - which meant lights/horn/
//  jake/aux lived on channels 7-10 and were unreachable on a 6-channel PWM radio.
//  Now CH_* is a FUNCTION index and this maps each function to whatever channel
//  the user's transmitter actually puts it on. Web-settable, saved to EEPROM.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "Config.h"

#define CM_N 10          // one slot per CH_* function index
// Slot 2 was never a function. It now holds ONE flag: 0 = turn signals NOT swapped,
// anything else (incl. the old default 2) = swapped, which is the default. Was: 1 = swapped
// left/right (the settings tables are full; this byte was already being saved).
#define CH_SIGREV 2
#define CM_UNUSED 16     // "not used": RC.ch(16) is always 1500, so the function sits at rest

class ChanMap {
public:
    void begin();                       // load from EEPROM (defaults if unwritten)
    void save();
    uint8_t of(uint8_t fn) const { return fn < CM_N ? _ch[fn] : 0; }   // function -> RC channel
    bool set(uint8_t fn, uint8_t chan);  // returns false on a bad index
    uint8_t raw(uint8_t fn) const { return of(fn); }
    // SHIFT SWITCH (Mat 2026-12-17): an optional channel that gives the aux
    // buttons a second function while it is on. Not used = nothing changes.
    // Lives in Preferences ("rccal"/"shift"), not in the EEPROM map: slot 4 of
    // the map (the dead BRAKE entry) still holds an old channel on saved trucks.
    uint8_t shift() const { return _shift; }
    void setShift(uint8_t chan);        // saves when it changes
private:
    // defaults reproduce the old hardcoded behaviour exactly
    // Defaults match the beier firmware's CHANNELS.md, converted to the 0-based
    // index RC.ch() wants. They were a straight 0..9 identity map, which meant
    // every function read one channel too low: gear landed on CH4 - the left
    // stick on a typical radio - instead of the CH7 switch.
    //
    //   index  function     beier channel   RC.ch() index
    //     0    STEERING     CH1             0
    //     1    THROTTLE     CH3             2
    //     2    (unused)     -               2
    //     3    GEAR         CH7             6
    //     4    BRAKE        (unused)        3
    //     5    ENGINE       CH5             4
    //     6    LIGHTS       CH8             7
    //     7    HORN         CH6             5
    //     8    JAKE         (spare)         8
    //     9    AUX          (spare)         9
    // BRAKE (nothing reads it), JAKE and AUX start unassigned: they used to sit
    // on channels 9 and 10, which an 8-channel radio does not have.
    uint8_t _shift = CM_UNUSED;
    uint8_t _ch[CM_N] = { 0, 2, 2, 6, CM_UNUSED, 4, 7, 5, CM_UNUSED, CM_UNUSED };
};
extern ChanMap Chan;
