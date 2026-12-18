// bus_taint.h - COMPILE-ONLY check of the raw-bus rules in board_config.h.
//
// Included by board_config.h when the sketch is built with -DBUS_TAINT_CHECK=1.
// It turns raw bus samples and pin masks into C++ types that allow only what
// board_config.h allows, so that every place where a raw GPIO sample is used as
// an address (or an address is masked with a pin mask) stops the build:
//
//   bus_raw_t        a raw sample: gpio_get_all(), possibly masked. Allowed:
//                    & pin mask, == / != another raw value or a pin mask, | raw,
//                    >> D0_PIN / HALT_PIN (data byte, HALT bit), use as a
//                    condition, and the CART_ADDR*() macros. Nothing else - no
//                    arithmetic, no literal masks, no conversion to an integer.
//   *_PIN_MASK       a pin mask: combines with other pin masks and raw values,
//                    never with an address (uint32_t). D0-D7 masks are a
//                    separate kind that may also mask plain integers (the data
//                    byte is not an address on any board).
//   CART_ADDR*()     accept ONLY a raw value: applying one to something that is
//                    already an address would shift it twice on board B.
//
// Why compile-time: on PicoA10400 and Pico2A10400 bit n of a sample IS An, so a
// raw value used as an address works there and fails only on Pico2A10400B -
// invisible to every test on the existing boards. The values computed here are
// meaningless; the build exists to fail. NEVER flash a BUS_TAINT_CHECK build.

#ifndef BUS_TAINT_H
#define BUS_TAINT_H

#ifndef __cplusplus
#error "bus_taint.h needs C++ (the sketch is compiled as C++)"
#endif
#include <cstddef>
#include <cstdint>

struct bt_mask {                       // pin mask (address, control or any pin)
  uint32_t v;
  explicit constexpr operator uint32_t() const { return v; }   // explicit casts only
};
struct bt_dmask {                      // D0-D7 pin mask
  uint32_t v;
  explicit constexpr operator uint32_t() const { return v; }
};
struct bt_shift {                      // D0_PIN / HALT_PIN: the only legal >> of a raw value
  int n;
  constexpr operator int() const { return n; }
};
struct bt_raw {
  uint32_t v;
  bt_raw() = default;
  constexpr bt_raw(std::nullptr_t) : v(0) {}          // "= 0" (literal zero only)
  explicit constexpr bt_raw(uint32_t x, int) : v(x) {}
  explicit constexpr operator bool() const { return v != 0; }
};

constexpr bt_mask  operator|(bt_mask a, bt_mask b)   { return bt_mask{a.v | b.v}; }
constexpr bt_mask  operator|(bt_mask a, bt_dmask b)  { return bt_mask{a.v | b.v}; }
constexpr bt_mask  operator|(bt_dmask a, bt_mask b)  { return bt_mask{a.v | b.v}; }
constexpr bt_dmask operator|(bt_dmask a, bt_dmask b) { return bt_dmask{a.v | b.v}; }
constexpr bt_mask  operator~(bt_mask a)              { return bt_mask{~a.v}; }

inline bt_raw operator&(bt_raw r, bt_mask m)   { return bt_raw(r.v & m.v, 0); }
inline bt_raw operator&(bt_mask m, bt_raw r)   { return bt_raw(r.v & m.v, 0); }
inline bt_raw operator&(bt_raw r, bt_dmask m)  { return bt_raw(r.v & m.v, 0); }
inline bt_raw operator|(bt_raw a, bt_raw b)    { return bt_raw(a.v | b.v, 0); }
inline uint32_t operator&(uint32_t x, bt_dmask m) { return x & m.v; }
inline uint32_t operator>>(bt_raw r, bt_shift s)  { return r.v >> s.n; }

inline bool operator==(bt_raw a, bt_raw b)  { return a.v == b.v; }
inline bool operator!=(bt_raw a, bt_raw b)  { return a.v != b.v; }
inline bool operator==(bt_raw a, bt_mask b) { return a.v == b.v; }
inline bool operator!=(bt_raw a, bt_mask b) { return a.v != b.v; }
inline bool operator==(bt_mask b, bt_raw a) { return a.v == b.v; }
inline bool operator!=(bt_mask b, bt_raw a) { return a.v != b.v; }
inline bool operator==(bt_raw a, bt_dmask b) { return a.v == b.v; }
inline bool operator!=(bt_raw a, bt_dmask b) { return a.v != b.v; }

// The SDK calls that take a pin mask.
static inline void gpio_init_mask(bt_mask m)                       { gpio_init_mask(m.v); }
static inline void gpio_set_dir_in_masked(bt_mask m)               { gpio_set_dir_in_masked(m.v); }
static inline void gpio_set_dir_out_masked(bt_mask m)              { gpio_set_dir_out_masked(m.v); }
static inline void gpio_set_dir_in_masked(bt_dmask m)              { gpio_set_dir_in_masked(m.v); }
static inline void gpio_set_dir_out_masked(bt_dmask m)             { gpio_set_dir_out_masked(m.v); }
static inline void gpio_put_masked(bt_dmask m, uint32_t value)     { gpio_put_masked(m.v, value); }
static inline void gpio_put_masked(bt_mask m, uint32_t value)      { gpio_put_masked(m.v, value); }

// The one source of raw values.
static inline bt_raw bt_gpio_get_all(void) { return bt_raw(sio_hw->gpio_in, 0); }
#define gpio_get_all() bt_gpio_get_all()

// Raw -> address: raw values only.
static inline uint32_t bt_addr13(bt_raw r)  { return r.v; }
static inline uint32_t bt_addr15(bt_raw r)  { return r.v; }
static inline uint32_t bt_addrbus(bt_raw r) { return r.v; }
#undef CART_ADDR13
#undef CART_ADDR15
#undef CART_ADDR_BUS
#define CART_ADDR13(raw)   bt_addr13(raw)
#define CART_ADDR15(raw)   bt_addr15(raw)
#define CART_ADDR_BUS(raw) bt_addrbus(raw)
#ifdef CART_ADDR16
#undef CART_ADDR16
static inline uint32_t bt_addr16(bt_raw r)  { return r.v; }
#define CART_ADDR16(raw)   bt_addr16(raw)
#endif

// Address constant -> pins, data byte -> pins.
#undef CART_PHYS13
#undef CART_PHYS15
#undef CART_DATA_RAW
#define CART_PHYS13(la)    (bt_mask{(uint32_t)(la)})
#define CART_PHYS15(la)    (bt_mask{(uint32_t)(la)})
#define CART_DATA_RAW(b)   (bt_dmask{(uint32_t)(b)})
#undef BUS_RAW_NONE
#undef BUS_RAW_BITS
#define BUS_RAW_NONE       (bt_raw(0xFFFFFFFFu, 0))
#define BUS_RAW_BITS(raw)  (bt_raw_bits(raw))
static inline uint32_t bt_raw_bits(bt_raw r) { return r.v; }

typedef bt_raw bt_bus_raw_t;
#define bus_raw_t bt_bus_raw_t

// Every pin mask and the two shift amounts, re-declared as the types above.
#define BT_MASK(name)  static constexpr bt_mask  bt_##name = bt_mask{(uint32_t)(name)};
#define BT_DMASK(name) static constexpr bt_dmask bt_##name = bt_dmask{(uint32_t)(name)};
BT_MASK(A0_PIN_MASK) BT_MASK(A1_PIN_MASK) BT_MASK(A2_PIN_MASK) BT_MASK(A3_PIN_MASK)
BT_MASK(A4_PIN_MASK) BT_MASK(A5_PIN_MASK) BT_MASK(A6_PIN_MASK) BT_MASK(A7_PIN_MASK)
BT_MASK(A8_PIN_MASK) BT_MASK(A9_PIN_MASK) BT_MASK(A10_PIN_MASK) BT_MASK(A11_PIN_MASK)
BT_MASK(A12_PIN_MASK) BT_MASK(A13_PIN_MASK) BT_MASK(A14_PIN_MASK) BT_MASK(A15_PIN_MASK)
BT_MASK(RW_PIN_MASK) BT_MASK(CLK_PIN_MASK) BT_MASK(LED_PIN_MASK)
BT_MASK(ALL_GPIO_MASK) BT_MASK(BUS_PIN_MASK) BT_MASK(BUS_H_PIN_MASK)
BT_MASK(STATUS_PIN_MASK) BT_MASK(READ_PIN_MASK) BT_MASK(ALWAYS_IN_MASK)
BT_DMASK(D0_PIN_MASK) BT_DMASK(D1_PIN_MASK) BT_DMASK(D2_PIN_MASK) BT_DMASK(D3_PIN_MASK)
BT_DMASK(D4_PIN_MASK) BT_DMASK(D5_PIN_MASK) BT_DMASK(D6_PIN_MASK) BT_DMASK(D7_PIN_MASK)
BT_DMASK(DATA_PIN_MASK)
#undef A0_PIN_MASK
#undef A1_PIN_MASK
#undef A2_PIN_MASK
#undef A3_PIN_MASK
#undef A4_PIN_MASK
#undef A5_PIN_MASK
#undef A6_PIN_MASK
#undef A7_PIN_MASK
#undef A8_PIN_MASK
#undef A9_PIN_MASK
#undef A10_PIN_MASK
#undef A11_PIN_MASK
#undef A12_PIN_MASK
#undef A13_PIN_MASK
#undef A14_PIN_MASK
#undef A15_PIN_MASK
#undef RW_PIN_MASK
#undef CLK_PIN_MASK
#undef LED_PIN_MASK
#undef ALL_GPIO_MASK
#undef BUS_PIN_MASK
#undef BUS_H_PIN_MASK
#undef STATUS_PIN_MASK
#undef READ_PIN_MASK
#undef ALWAYS_IN_MASK
#undef D0_PIN_MASK
#undef D1_PIN_MASK
#undef D2_PIN_MASK
#undef D3_PIN_MASK
#undef D4_PIN_MASK
#undef D5_PIN_MASK
#undef D6_PIN_MASK
#undef D7_PIN_MASK
#undef DATA_PIN_MASK
#define A0_PIN_MASK     bt_A0_PIN_MASK
#define A1_PIN_MASK     bt_A1_PIN_MASK
#define A2_PIN_MASK     bt_A2_PIN_MASK
#define A3_PIN_MASK     bt_A3_PIN_MASK
#define A4_PIN_MASK     bt_A4_PIN_MASK
#define A5_PIN_MASK     bt_A5_PIN_MASK
#define A6_PIN_MASK     bt_A6_PIN_MASK
#define A7_PIN_MASK     bt_A7_PIN_MASK
#define A8_PIN_MASK     bt_A8_PIN_MASK
#define A9_PIN_MASK     bt_A9_PIN_MASK
#define A10_PIN_MASK    bt_A10_PIN_MASK
#define A11_PIN_MASK    bt_A11_PIN_MASK
#define A12_PIN_MASK    bt_A12_PIN_MASK
#define A13_PIN_MASK    bt_A13_PIN_MASK
#define A14_PIN_MASK    bt_A14_PIN_MASK
#define A15_PIN_MASK    bt_A15_PIN_MASK
#define RW_PIN_MASK     bt_RW_PIN_MASK
#define CLK_PIN_MASK    bt_CLK_PIN_MASK
#define LED_PIN_MASK    bt_LED_PIN_MASK
#define ALL_GPIO_MASK   bt_ALL_GPIO_MASK
#define BUS_PIN_MASK    bt_BUS_PIN_MASK
#define BUS_H_PIN_MASK  bt_BUS_H_PIN_MASK
#define STATUS_PIN_MASK bt_STATUS_PIN_MASK
#define READ_PIN_MASK   bt_READ_PIN_MASK
#define ALWAYS_IN_MASK  bt_ALWAYS_IN_MASK
#define D0_PIN_MASK     bt_D0_PIN_MASK
#define D1_PIN_MASK     bt_D1_PIN_MASK
#define D2_PIN_MASK     bt_D2_PIN_MASK
#define D3_PIN_MASK     bt_D3_PIN_MASK
#define D4_PIN_MASK     bt_D4_PIN_MASK
#define D5_PIN_MASK     bt_D5_PIN_MASK
#define D6_PIN_MASK     bt_D6_PIN_MASK
#define D7_PIN_MASK     bt_D7_PIN_MASK
#define DATA_PIN_MASK   bt_DATA_PIN_MASK
#ifdef BUS15_PIN_MASK
BT_MASK(BUS15_PIN_MASK)
#undef BUS15_PIN_MASK
#define BUS15_PIN_MASK  bt_BUS15_PIN_MASK
#endif
#ifdef HALT_PIN_MASK
BT_MASK(HALT_PIN_MASK)
#undef HALT_PIN_MASK
#define HALT_PIN_MASK   bt_HALT_PIN_MASK
#endif
#ifdef IRQ_PIN_MASK
BT_MASK(IRQ_PIN_MASK)
#undef IRQ_PIN_MASK
#define IRQ_PIN_MASK    bt_IRQ_PIN_MASK
#endif

static constexpr int bt_D0_PIN = D0_PIN;
#undef D0_PIN
#define D0_PIN (bt_shift{bt_D0_PIN})
#ifdef HALT_PIN
static constexpr int bt_HALT_PIN = HALT_PIN;
#undef HALT_PIN
#define HALT_PIN (bt_shift{bt_HALT_PIN})
#endif

#endif // BUS_TAINT_H
