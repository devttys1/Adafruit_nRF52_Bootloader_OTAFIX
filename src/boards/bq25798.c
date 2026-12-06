/*
 * BQ25798 solar charger setup for WisBlock base boards that carry one on I2C1
 * (e.g. the RAK 1 W MPPT baseboard). Enabled per board by adding it in board.mk:
 *
 *   C_SRC += src/boards/bq25798.c
 *
 * It provides board_init2(), so a board using it must not define its own.
 *
 * On every boot, before DFU/USB/BLE start and before the application runs, this:
 *   1. checks the bus is idle (frees a target holding SDA low with up to 9 SCL clocks),
 *   2. probes 0x6B and checks REG48 PN[5:3] == 011b (BQ25798); if not, does nothing,
 *   3. disables the I2C watchdog (REG10 WATCHDOG[2:0] = 000) so the charger stays in
 *      host mode when the application never talks to it,
 *   4. sets REG15 VOC_PCT and EN_MPPT (VOC_DLY / VOC_RATE left at their defaults),
 *   5. reads back REG10/REG15, VINDPM and the status/fault registers, then releases the
 *      bus. The result is one line in INFO_UF2.TXT (double-tap reset to see it).
 *
 * Register facts are from TI SLUSDV2C (rev. June 2026):
 *   - REG10 reset 0x85: VBUS_BACKUP[7:6] VAC_OVP[5:4] WD_RST[3] WATCHDOG[2:0]
 *   - REG15 reset 0xAA: VOC_PCT[7:5] VOC_DLY[4:3] VOC_RATE[2:1] EN_MPPT[0]
 *   - EN_MPPT is reset only by REG_RST (not by a watchdog expiry), but the charger
 *     clears it, and refuses to set it, while VBUS < VBUS_PRESENT or VBAT < VSYSMIN.
 *     So it only takes effect if the panel is up when the bootloader runs, and it is
 *     lost each time the panel output goes away (dusk) until the next boot. Confirmed on
 *     the bench 2026-11-14. Keeping MPPT on across days needs the application to set
 *     EN_MPPT again when VBUS returns.
 *
 * Bare-metal TWIM0, polled, 100 kHz, every wait bounded. About 2 ms with a BQ25798,
 * under 1 ms without, BQ25798_SCL_WAIT_MS at most if SCL is held low. Any failure
 * just returns and the boot carries on.
 */

#include "boards.h"
#include "nrf_gpio.h"
#include <string.h>

#ifndef BQ25798_SDA_PIN
#define BQ25798_SDA_PIN     _PINNUM(0, 13)   // WB_I2C1_SDA (RAK4631 / RAK3401)
#endif
#ifndef BQ25798_SCL_PIN
#define BQ25798_SCL_PIN     _PINNUM(0, 14)   // WB_I2C1_SCL
#endif

#define BQ25798_ADDR        0x6B

#define REG10_CHG_CTRL1     0x10
#define REG15_MPPT_CTRL     0x15
#define REG48_PART_INFO     0x48

#define REG10_WATCHDOG_Msk  0x07
#define REG15_VOC_PCT_Pos   5
#define REG15_VOC_PCT_Msk   (0x07 << REG15_VOC_PCT_Pos)
#define REG15_EN_MPPT_Msk   0x01
#define REG48_PN_Pos        3
#define REG48_PN_Msk        (0x07 << REG48_PN_Pos)
#define REG48_PN_BQ25798    0x03

// VINDPM = VOC x VOC_PCT. Pick the step nearest the panel's Vmp/Voc:
//   0 = 0.5625  1 = 0.625  2 = 0.6875  3 = 0.75
//   4 = 0.8125  5 = 0.875 (chip default)  6 = 0.9375  7 = 1.0
#ifndef BQ25798_DIAG
#define BQ25798_DIAG 0     // 1: keep a boot history and show it in INFO_UF2.TXT
#endif

// Default 4 (0.8125) for the 1.5 W panels on the BOM (Vmp/Voc ~0.8, as in TI's
// application example). Override with `make BQ25798_VOC_PCT=n`.
#ifndef BQ25798_VOC_PCT
#define BQ25798_VOC_PCT     4
#endif

#if BQ25798_VOC_PCT < 0 || BQ25798_VOC_PCT > 7
#error "BQ25798_VOC_PCT must be 0..7"
#endif

// Bound on each wait for a TWIM event, in 10 us steps. One byte at 100 kHz is
// ~90 us, the longest transfer here is 3 bytes, so 2 ms is plenty.
#define TWI_TIMEOUT_STEPS   200

#define TWIM                NRF_TWIM0

// Internal pull-ups during the transfer (see bq25798_init)
#define BQ_PULL             NRF_GPIO_PIN_PULLUP

// How long to wait for a low SCL to be released before giving up (ms, max 255)
#ifndef BQ25798_SCL_WAIT_MS
#define BQ25798_SCL_WAIT_MS 10
#endif

// What happened at boot, shown in INFO_UF2.TXT (see board_info_append below)
enum {
  BQ_ST_NOT_RUN = 0, BQ_ST_BUS_LOW, BQ_ST_NO_ACK, BQ_ST_NOT_BQ25798, BQ_ST_IO_ERR, BQ_ST_OK
};
static const char* const bq_st_name[] = { "not run", "bus low", "no ack", "not bq25798", "i2c error", "ok" };

#define REG05_VINDPM        0x05
#define REG1B_STATUS0       0x1B   // REG1B..REG21: charger status 0-4, fault status 0-1
#define BQ_STATUS_N         7

static struct {
  uint8_t st;
  uint8_t lines;     // SDA bit0, SCL bit1, at first look
  uint8_t recover;   // clocks used to free SDA (0 = not needed, FF = failed)
  uint8_t scl_wait;  // ms waited for SCL to go high
  uint8_t pi;
  uint8_t r10_before, r10_after;
  uint8_t r15_before, r15_after;
  uint8_t vindpm;
  uint8_t status[BQ_STATUS_N];
} bq_diag;

static bool twi_wait_done(void) {
  for (uint32_t i = 0; i < TWI_TIMEOUT_STEPS; i++) {
    if (TWIM->EVENTS_ERROR) {
      // NACK or overrun: issue STOP (the shortcuts below end on STOPPED only on success)
      TWIM->EVENTS_ERROR = 0;
      TWIM->TASKS_STOP = 1;
      for (uint32_t j = 0; j < TWI_TIMEOUT_STEPS && !TWIM->EVENTS_STOPPED; j++) NRFX_DELAY_US(10);
      return false;
    }
    if (TWIM->EVENTS_STOPPED) return true;
    NRFX_DELAY_US(10);
  }
  // Timed out (bus stuck): force a stop and give up
  TWIM->TASKS_STOP = 1;
  NRFX_DELAY_US(200);
  return false;
}

static void twi_clear_events(void) {
  TWIM->EVENTS_STOPPED   = 0;
  TWIM->EVENTS_ERROR     = 0;
  TWIM->EVENTS_LASTTX    = 0;
  TWIM->EVENTS_LASTRX    = 0;
  TWIM->EVENTS_SUSPENDED = 0;
  TWIM->ERRORSRC         = TWIM->ERRORSRC; // write-1-to-clear
}

// Read n consecutive registers (the BQ25798 auto-increments). buf must be in RAM (EasyDMA).
static bool bq_read_n(uint8_t reg, uint8_t* buf, uint8_t n) {
  uint8_t tx = reg;

  twi_clear_events();
  TWIM->TXD.PTR    = (uint32_t) &tx;
  TWIM->TXD.MAXCNT = 1;
  TWIM->RXD.PTR    = (uint32_t) buf;
  TWIM->RXD.MAXCNT = n;
  TWIM->SHORTS     = TWIM_SHORTS_LASTTX_STARTRX_Msk | TWIM_SHORTS_LASTRX_STOP_Msk;
  TWIM->TASKS_STARTTX = 1;

  return twi_wait_done() && (TWIM->RXD.AMOUNT == n);
}

static bool bq_read(uint8_t reg, uint8_t* val) {
  return bq_read_n(reg, val, 1);
}

static bool bq_write(uint8_t reg, uint8_t val) {
  uint8_t tx[2] = {reg, val};

  twi_clear_events();
  TWIM->TXD.PTR    = (uint32_t) tx;
  TWIM->TXD.MAXCNT = 2;
  TWIM->SHORTS     = TWIM_SHORTS_LASTTX_STOP_Msk;
  TWIM->TASKS_STARTTX = 1;

  return twi_wait_done() && (TWIM->TXD.AMOUNT == 2);
}

static uint8_t bq_configure(void) {
  uint8_t r;

  // 1. Probe: no ACK or wrong part -> leave alone (other base boards)
  if (!bq_read(REG48_PART_INFO, &bq_diag.pi)) return BQ_ST_NO_ACK;
  if (((bq_diag.pi & REG48_PN_Msk) >> REG48_PN_Pos) != REG48_PN_BQ25798) return BQ_ST_NOT_BQ25798;

  // 2. Watchdog off, other REG10 bits kept
  if (!bq_read(REG10_CHG_CTRL1, &bq_diag.r10_before)) return BQ_ST_IO_ERR;
  r = bq_diag.r10_before;
  if (r & REG10_WATCHDOG_Msk) {
    if (!bq_write(REG10_CHG_CTRL1, r & ~REG10_WATCHDOG_Msk)) return BQ_ST_IO_ERR;
  }

  // 3 + 4. VOC_PCT and EN_MPPT in one write, VOC_DLY / VOC_RATE kept
  if (!bq_read(REG15_MPPT_CTRL, &bq_diag.r15_before)) return BQ_ST_IO_ERR;
  r = (bq_diag.r15_before & ~REG15_VOC_PCT_Msk) | (BQ25798_VOC_PCT << REG15_VOC_PCT_Pos) | REG15_EN_MPPT_Msk;
  if (!bq_write(REG15_MPPT_CTRL, r)) return BQ_ST_IO_ERR;

  // 5. Read back, plus VINDPM and the status/fault registers for diagnosis. EN_MPPT reads 0
  // when VBUS is absent or VBAT < VSYSMIN: nothing more the bootloader can do about that.
  (void) bq_read(REG10_CHG_CTRL1, &bq_diag.r10_after);
  (void) bq_read(REG15_MPPT_CTRL, &bq_diag.r15_after);
  (void) bq_read(REG05_VINDPM, &bq_diag.vindpm);
  (void) bq_read_n(REG1B_STATUS0, bq_diag.status, BQ_STATUS_N);
  return BQ_ST_OK;
}

#if BQ25798_DIAG
static void bq_hist_add(void);
#endif

// Line levels: bit0 = SDA, bit1 = SCL
static uint8_t bus_levels(void) {
  return (nrf_gpio_pin_read(BQ25798_SDA_PIN) ? 1 : 0) | (nrf_gpio_pin_read(BQ25798_SCL_PIN) ? 2 : 0);
}

// Free a target that is holding SDA low because a reset cut a transfer short (the BQ25798
// keeps its supply when the nRF resets): clock SCL until it lets go, up to 9 clocks, then
// send a STOP. Returns the number of clocks used, or 0xFF if SDA is still low.
static uint8_t bus_recover(void) {
  uint8_t n = 0;

  // SCL as open-drain output, released (high via the pull-up)
  nrf_gpio_pin_set(BQ25798_SCL_PIN);
  nrf_gpio_cfg(BQ25798_SCL_PIN, NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_CONNECT,
               BQ_PULL, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);

  while (!nrf_gpio_pin_read(BQ25798_SDA_PIN) && n < 9) {
    nrf_gpio_pin_clear(BQ25798_SCL_PIN); NRFX_DELAY_US(5);
    nrf_gpio_pin_set(BQ25798_SCL_PIN);   NRFX_DELAY_US(5);
    n++;
  }
  if (!nrf_gpio_pin_read(BQ25798_SDA_PIN)) n = 0xFF;

  // STOP: SDA low -> high while SCL is high
  nrf_gpio_pin_clear(BQ25798_SCL_PIN); NRFX_DELAY_US(5);
  nrf_gpio_pin_clear(BQ25798_SDA_PIN);
  nrf_gpio_cfg(BQ25798_SDA_PIN, NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_CONNECT,
               BQ_PULL, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
  NRFX_DELAY_US(5);
  nrf_gpio_pin_set(BQ25798_SCL_PIN); NRFX_DELAY_US(5);
  nrf_gpio_pin_set(BQ25798_SDA_PIN); NRFX_DELAY_US(5);

  nrf_gpio_cfg_input(BQ25798_SDA_PIN, BQ_PULL);
  nrf_gpio_cfg_input(BQ25798_SCL_PIN, BQ_PULL);
  NRFX_DELAY_US(10);
  return n;
}

static void bq25798_init(void) {
  // The board has 5.1k pull-ups to 3V3 (the nRF's own rail), but the nRF's ~13k internal
  // pull-ups are on as well for the few ms this runs (BQ_PULL): a board whose external
  // pull-up is open still works then (as it does under Adafruit's Wire, which enables them).
  // In parallel with 5.1k that is ~3.7k, fine for 100 kHz. Pins go back to reset state after.
  nrf_gpio_cfg_input(BQ25798_SDA_PIN, BQ_PULL);
  nrf_gpio_cfg_input(BQ25798_SCL_PIN, BQ_PULL);
  NRFX_DELAY_US(10);

  // SCL low: only a controller, or a target clock-stretching, should drive it. Wait for it
  // up to BQ25798_SCL_WAIT_MS, then leave the bus alone.
  bq_diag.lines = bus_levels();
  uint32_t i;
  for (i = 0; i < BQ25798_SCL_WAIT_MS * 10 && !(bus_levels() & 2); i++) NRFX_DELAY_US(100);
  bq_diag.scl_wait = (uint8_t) ((i + 9) / 10);
  bq_diag.recover = 0;

  // SDA low with SCL high: a target stuck mid-byte. Recover the bus.
  if (bq_diag.lines == 2) bq_diag.recover = bus_recover();

  bool const bus_idle = (bus_levels() == 3);

  bq_diag.st = BQ_ST_BUS_LOW;
  if (bus_idle) {
    // Pins as the TWIM wants them: input connected, standard-0 disconnect-1 (plus BQ_PULL)
    nrf_gpio_cfg(BQ25798_SCL_PIN, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 BQ_PULL, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);
    nrf_gpio_cfg(BQ25798_SDA_PIN, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT,
                 BQ_PULL, NRF_GPIO_PIN_S0D1, NRF_GPIO_PIN_NOSENSE);

    TWIM->PSEL.SCL  = BQ25798_SCL_PIN;
    TWIM->PSEL.SDA  = BQ25798_SDA_PIN;
    TWIM->FREQUENCY = TWIM_FREQUENCY_FREQUENCY_K100;
    TWIM->ADDRESS   = BQ25798_ADDR;
    TWIM->ENABLE    = TWIM_ENABLE_ENABLE_Enabled;

    bq_diag.st = bq_configure();

    // Release the peripheral and pins for the application
    TWIM->SHORTS = 0;
    TWIM->ENABLE = TWIM_ENABLE_ENABLE_Disabled;
    TWIM->PSEL.SCL = 0xFFFFFFFFUL;
    TWIM->PSEL.SDA = 0xFFFFFFFFUL;
    twi_clear_events();
  }

  nrf_gpio_cfg_default(BQ25798_SDA_PIN);
  nrf_gpio_cfg_default(BQ25798_SCL_PIN);

#if BQ25798_DIAG
  bq_hist_add();
#endif
}

// Called at the end of board_init() (weak default in boards.c)
void board_init2(void) {
  bq25798_init();
}

#if BQ25798_DIAG
// Last few boots, kept in RAM the bootloader never uses so it survives pin and soft resets
// (the application may overwrite it; the magic check then just restarts the history).
#define BQ_HIST_N    6
#define BQ_HIST_ADDR 0x20030000UL
typedef struct {
  uint32_t magic;
  uint32_t count;
  uint8_t  rec[BQ_HIST_N][4];  // resetreas, lines at first look, scl_wait ms, status
} bq_hist_t;
#define BQ_HIST ((volatile bq_hist_t*) BQ_HIST_ADDR)
#define BQ_HIST_MAGIC 0xB0257980UL

static void bq_hist_add(void) {
  volatile bq_hist_t* h = BQ_HIST;
  if (h->magic != BQ_HIST_MAGIC) { h->magic = BQ_HIST_MAGIC; h->count = 0; }
  uint32_t const rr = NRF_POWER->RESETREAS; // not cleared by the bootloader
  volatile uint8_t* r = h->rec[h->count % BQ_HIST_N];
  // bit0 pin reset, bit1 watchdog, bit2 soft reset, bit3 lockup, bit4 wake from System OFF
  r[0] = (uint8_t) ((rr & 0x0F) | ((rr & POWER_RESETREAS_OFF_Msk) ? 0x10 : 0));
  r[1] = bq_diag.lines;
  r[2] = bq_diag.scl_wait;
  r[3] = bq_diag.st;
  h->count++;
}
#endif

static void hex8(char* p, uint8_t v) {
  static const char hx[] = "0123456789ABCDEF";
  p[0] = hx[v >> 4];
  p[1] = hx[v & 0xF];
}

// INFO_UF2.TXT line, e.g.
//   BQ25798: ok sda/scl=11 48=19 10=85>80 15=AA>23 05=42 1B-21=02 00 ...
// sda/scl are the line levels found at boot; rec= is how many clocks bus recovery took.
// 10/15 are before>after, 05 is VINDPM (100 mV/LSB), 1B-21 the status and fault registers.
void board_info_append(char* buf, uint32_t bufsize) {
  char line[128];
  char* p = line;
  const char* name = bq_st_name[bq_diag.st];

  #define PUTS(str) do { const char* _s = (str); while (*_s) *p++ = *_s++; } while (0)
  #define PUTH(v)   do { hex8(p, (v)); p += 2; } while (0)

  PUTS("BQ25798: "); PUTS(name);
  PUTS(" sda/scl="); *p++ = '0' + (bq_diag.lines & 1); *p++ = '0' + ((bq_diag.lines >> 1) & 1);
  if (bq_diag.recover) { PUTS(" rec="); PUTH(bq_diag.recover); }
  if (bq_diag.st >= BQ_ST_NOT_BQ25798) { PUTS(" 48="); PUTH(bq_diag.pi); }
  if (bq_diag.st == BQ_ST_OK) {
    PUTS(" 10="); PUTH(bq_diag.r10_before); *p++ = '>'; PUTH(bq_diag.r10_after);
    PUTS(" 15="); PUTH(bq_diag.r15_before); *p++ = '>'; PUTH(bq_diag.r15_after);
    PUTS(" 05="); PUTH(bq_diag.vindpm);
    PUTS(" 1B-21=");
    for (int i = 0; i < BQ_STATUS_N; i++) { PUTH(bq_diag.status[i]); if (i < BQ_STATUS_N - 1) *p++ = ' '; }
  }
  PUTS("\r\n");
  *p = 0;

#if BQ25798_DIAG
  // History, newest first: rr=RESETREAS l=SDA|SCL<<1 w=ms waited for SCL, s=status
  uint32_t len0 = strlen(buf);
  if (len0 + (uint32_t) (p - line) < bufsize) { strcat(buf, line); len0 = strlen(buf); }
  p = line;
  volatile bq_hist_t* h = BQ_HIST;
  uint32_t n = (h->magic == BQ_HIST_MAGIC) ? h->count : 0;
  // Line levels now (INFO_UF2 is built at USB start, well after board_init2)
  nrf_gpio_cfg_input(BQ25798_SDA_PIN, NRF_GPIO_PIN_NOPULL);
  nrf_gpio_cfg_input(BQ25798_SCL_PIN, NRF_GPIO_PIN_NOPULL);
  NRFX_DELAY_US(10);
  uint8_t const now = bus_levels();
  nrf_gpio_cfg_default(BQ25798_SDA_PIN);
  nrf_gpio_cfg_default(BQ25798_SCL_PIN);
  PUTS("now sda/scl="); *p++ = '0' + (now & 1); *p++ = '0' + ((now >> 1) & 1);

  // Driven or floating? Read each line with the internal pull-up, then pull-down (~13k):
  // driven low = 00, floating = 10, pulled up (external 5.1k) = 11.
  static const uint32_t pins[2] = { BQ25798_SDA_PIN, BQ25798_SCL_PIN };
  static const char* const pin_name[2] = { " sda pu/pd=", " scl pu/pd=" };
  for (int k = 0; k < 2; k++) {
    nrf_gpio_cfg_input(pins[k], NRF_GPIO_PIN_PULLUP);   NRFX_DELAY_US(200);
    uint32_t const pu = nrf_gpio_pin_read(pins[k]);
    nrf_gpio_cfg_input(pins[k], NRF_GPIO_PIN_PULLDOWN); NRFX_DELAY_US(200);
    uint32_t const pd = nrf_gpio_pin_read(pins[k]);
    nrf_gpio_cfg_default(pins[k]);
    PUTS(pin_name[k]); *p++ = '0' + pu; *p++ = '0' + pd;
  }
  PUTS(" hist:");
  for (uint32_t k = 0; k < n && k < BQ_HIST_N; k++) {
    volatile uint8_t* r = h->rec[(n - 1 - k) % BQ_HIST_N];
    *p++ = ' '; PUTH(r[0]); *p++ = '/'; *p++ = '0' + (r[1] & 1); *p++ = '0' + ((r[1] >> 1) & 1);
    *p++ = '/'; PUTH(r[2]); *p++ = '/'; *p++ = '0' + r[3];
  }
  PUTS("\r\n");
  *p = 0;
  if (len0 + (uint32_t) (p - line) < bufsize) strcat(buf, line);
  return;
#endif

  #undef PUTS
  #undef PUTH

  uint32_t len = strlen(buf);
  if (len + (uint32_t) (p - line) < bufsize) strcat(buf, line);
}
