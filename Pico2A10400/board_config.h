// board_config.h - Pico2A10400 (Raspberry Pi Pico 2, RP2350A)
//
// Everything this sketch knows about WHERE the cartridge bus sits on the
// GPIOs lives here: pin numbers, pin masks, and the macros that turn a raw
// GPIO sample into a 6502/6507 address. The rest of the sketch is shared
// with Pico2A10400B (the WeAct RP2350B carrier board), whose own copy of
// this file maps the same names to different pins - see
// Pico2A10400B/PLAN.md 5.2-5.3.
//
// THE RULE (board B, PLAN.md 5.3): a value read from the bus is RAW - bit n
// is GPIO n, not address line An. On this board A0-A14 happen to sit on
// GPIO0-14, so a raw sample masked with 0x7FFF already IS the address, and
// every macro below reduces to exactly the mask the code used before (the
// firmware binary is byte-identical). On board B A0 is GPIO1 and A14 is
// GPIO24, so code that treats raw bits as address bits is silently wrong
// there and nowhere else. Therefore:
//
//   * raw values may be masked with *_PIN_MASK and compared with other raw
//     values masked the same way ("has the address changed?");
//   * anything used AS AN ADDRESS - an array index, a comparison with an
//     address constant, a range test, address bits taken as a bank number,
//     a bit test with a literal such as 0x1000 - goes through CART_ADDR13(),
//     CART_ADDR15() or CART_ADDR_BUS() first, and then never meets a
//     *_PIN_MASK again (use the address literal: 0x4000, not A14_PIN_MASK);
//   * a constant that is compared with RAW bits but written as an address
//     goes through CART_PHYS13() / CART_PHYS15();
//   * variables that hold raw samples are declared bus_raw_t.
//
// Building with -DBUS_TAINT_CHECK=1 turns bus_raw_t and the pin masks into
// C++ types that enforce these rules at compile time (bus_taint.h). That
// build is a check only: never flash it.

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

// Pico pin usage definitions

#define A0_PIN    0
#define A1_PIN    1
#define A2_PIN    2
#define A3_PIN    3
#define A4_PIN    4
#define A5_PIN    5
#define A6_PIN    6
#define A7_PIN    7
#define A8_PIN    8
#define A9_PIN    9
#define A10_PIN  10
#define A11_PIN  11
#define A12_PIN  12
#define A13_PIN  13
#define A14_PIN  14
#define D0_PIN   15
#define D1_PIN   16
#define D2_PIN   17
#define D3_PIN   18
#define D4_PIN   19
#define D5_PIN   20
#define D6_PIN   21
#define D7_PIN   22
#define LED_PIN  25 //gpio 25
#define A15_PIN  26 // to manage
#define RW_PIN   27
#define CLK_PIN  28

// Pico pin usage masks
#define A0_PIN_MASK     0x00000001L //gpio 0
#define A1_PIN_MASK     0x00000002L
#define A2_PIN_MASK     0x00000004L
#define A3_PIN_MASK     0x00000008L
#define A4_PIN_MASK     0x00000010L
#define A5_PIN_MASK     0x00000020L
#define A6_PIN_MASK     0x00000040L
#define A7_PIN_MASK     0x00000080L
#define A8_PIN_MASK     0x00000100L
#define A9_PIN_MASK     0x00000200L
#define A10_PIN_MASK    0x00000400L
#define A11_PIN_MASK    0x00000800L
#define A12_PIN_MASK    0x00001000L  //
#define A13_PIN_MASK    0x00002000L  //
#define A14_PIN_MASK    0x00004000L  //
#define D0_PIN_MASK     0x00008000L //gpio 15
#define D1_PIN_MASK     0x00010000L
#define D2_PIN_MASK     0x00020000L
#define D3_PIN_MASK     0x00040000L
#define D4_PIN_MASK     0x00080000L  // gpio 19
#define D5_PIN_MASK     0x00100000L
#define D6_PIN_MASK     0x00200000L
#define D7_PIN_MASK     0x00400000L //gpio 22
#define filler          0x00800000L //gpio 23
#define filler1         0x01000000L //gpio 24
#define LED_PIN_MASK    0x02000000L //gpio 25
#define A15_PIN_MASK    0x04000000L //gpio 26
#define RW_PIN_MASK     0x08000000L //gpio 27
#define CLK_PIN_MASK    0x10000000L //gpio 28


// Aggregate Pico pin usage masks
#define ALL_GPIO_MASK  	0x1FFFFFFFL
#define BUS_PIN_MASK    0x00007FFFL
#define BUS15_PIN_MASK  0x04007FFFL
#define BUS_H_PIN_MASK  (A13_PIN_MASK | A14_PIN_MASK | A15_PIN_MASK ) // to check
#define DATA_PIN_MASK   0x007F8000L
#define STATUS_PIN_MASK 0x18000000L
#define READ_PIN_MASK    (A14_PIN_MASK | A15_PIN_MASK | RW_PIN_MASK)  //gpio 27

#define ALWAYS_IN_MASK  (BUS_PIN_MASK | STATUS_PIN_MASK)
#define ALWAYS_OUT_MASK (DATA_PIN_MASK)

#define SET_DATA_MODE_OUT   gpio_set_dir_out_masked(DATA_PIN_MASK)
#define SET_DATA_MODE_IN    gpio_set_dir_in_masked(DATA_PIN_MASK)

// ---- Raw bus sample -> address ------------------------------------------------
// The type of a variable that holds a raw sample (gpio_get_all(), possibly
// masked with *_PIN_MASK). A plain uint32_t: it only documents intent, and
// gives the BUS_TAINT_CHECK build something to check.
typedef uint32_t bus_raw_t;

// A0-A12: the 2600 cartridge address (A12 = the chip select).
#define CART_ADDR13(raw)    ((raw) & 0x1FFF)
// A0-A14.
#define CART_ADDR15(raw)    ((raw) & 0x7FFF)
// Exactly the address lines BUS_PIN_MASK covers, as an address: A0-A14 on this
// board (A15 is GPIO26, outside the mask - it is added by hand where needed),
// A0-A15 on PicoA10400. Shared code that used to write "raw & BUS_PIN_MASK" for
// an address writes CART_ADDR_BUS(raw), so it reads the same in every sketch.
#define CART_ADDR_BUS(raw)  ((raw) & BUS_PIN_MASK)
// The address bits CART_ADDR_BUS() keeps, as an ADDRESS mask - for trimming a
// value that is already an address (e.g. stripping the A15 a loop added) to
// what CART_ADDR_BUS() of a fresh sample would give.
#define CART_ADDR_BUS_BITS  0x00007FFFL

// The full 7800 address, A0-A15, as an address. On this board A15 is GPIO26,
// outside BUS_PIN_MASK, so it is moved down to bit 15 - the expression the flat
// 7800 and HSC loops already use. A loop whose window reaches above $7FFF must
// use this, not CART_ADDR_BUS(): the Bankset loops did not until 10.89, so a 32K
// half never answered at all and $C000-$FFFF of a 48K/52K half was served from
// $4000-$7FFF. PicoA10400 defines it as CART_ADDR_BUS() (its mask carries A15).
// A function, not a macro over (raw): the loops write CART_ADDR16(gpio_get_all()),
// and a macro naming its argument twice reads the bus twice - A0-A14 from one
// sample, A15 from the next. always_inline, because a bus loop must not call out.
static inline __attribute__((always_inline)) uint32_t cart_addr16_(uint32_t raw) {
  return (raw & BUS_PIN_MASK) | ((raw & A15_PIN_MASK) ? 0x8000u : 0u);
}
#define CART_ADDR16(raw)    cart_addr16_(raw)

// Address constant -> the pins that carry it, for comparisons against RAW bits.
// Compile-time constants only; A0-A12 for CART_PHYS13, A0-A14 for CART_PHYS15.
#define CART_PHYS13(la)     (la)
#define CART_PHYS15(la)     (la)

// A data byte as it appears on D0-D7 in a raw sample.
#define CART_DATA_RAW(b)    ((b) << D0_PIN)

// A raw value no masked sample can equal (a "nothing seen yet" sentinel), and
// a raw sample as a plain integer - for diagnostic logs only, never an address.
#define BUS_RAW_NONE        0xFFFFFFFFu
#define BUS_RAW_BITS(raw)   (raw)

#if BUS_TAINT_CHECK
#include "bus_taint.h"   // compile-only type check of the rules above - never flash
#endif

#endif // BOARD_CONFIG_H
