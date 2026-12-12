#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <lgpio.h>
#include <linux/spi/spidev.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/timex.h>
#include <time.h>
#include <unistd.h>

// Two displays are supported, chosen at start-up (default: tm1637):
//   clock --display vfd       the Sperry Panaplex front panel (74HC595 chain)
//   clock --display tm1637    a 6-digit TM1637 LED module
// or set CLOCK_DISPLAY=vfd|tm1637 in the environment.  The back-panel UTC
// offset encoder works with both.
//
// The VFD: the display is a Sperry SP-35x Panaplex (neon gas discharge) multiplexed
// display, not LEDs.  Each digit pair's anode is switched on in turn; between
// strobes its gas de-ionises, and if a pair stays dark too long some segments
// fail to re-strike ("dropped segments").  Sperry's multiplex spec:
//   refresh period   <= 10 ms typical with keep-alive (3 ms without)
//   anode on time    >= 80 us
//   inter-digit blank >= 40 us (55 us typical)
// With 3 pairs: 3 * (DWELL + GAP) ~= 5 ms refresh, ~200 Hz.
#define DWELL_US 1500 // how long each digit pair is lit
#define GAP_US 100    // everything off between pairs (de-ionisation time)
#define AUX_SETTLE_US 300 // U3 data-input RC settle time, see loadAux()

// aux latch (U3) bits, loaded once a second
#define BLANKING 4
#define DOTS 8
#define LOCK 1

#define GPIOCHIP 0 // /dev/gpiochip0 (the 40-pin header on all Pi models)

// 74HC595 chain on SPI0: GPIO 10 (MOSI) = data, 11 (SCLK) = clock,
// 8 (CE0) = latch.  CE0 goes high at the end of each transfer, which is the
// rising edge that latches the 595 outputs.
#define SPI_DEV "/dev/spidev0.0"
#define SPI_HZ 2000000
#define SR_DATA 10
#define SR_CLOCK 11
#define SR_LATCH 8
#define SR_BITS 32

// Bit positions in the 32-bit shift register image.
#define SR_SHIFT_LOWER 0   // bits 0-3: BCD of the right digit
#define SR_SHIFT_UPPER 4   // bits 4-7: BCD of the left digit
#define SR_BIT_BLANKING 8  // segment current on (drives the DM8880 program pin)
#define SR_BIT_SECONDS 9   // seconds anode
#define SR_BIT_MINUTES 10  // minutes anode
#define SR_BIT_HOURS 11    // hours anode
#define SR_BIT_LATCH_U3 12 // aux latch enable

// Front-panel "locked" LED: GPIO 26 (header pin 37, GND on pin 39 in the same row)
// -> 330 ohm -> LED -> GND.  Lit while the system clock is synchronised.
#define LOCK_LED_GPIO 26
static int lockLedOk = 0; // set once the pin is claimed

// TM1637 6-digit module, bit-banged on two spare header pins (not SPI, not
// the encoder).  GPIO 5 = header pin 29, GPIO 6 = header pin 31.
#define TM_CLK 5
#define TM_DIO 6
#define TM_BRIGHTNESS 3 // 0 (dim) .. 7 (bright)
#define TM_BIT_US 10    // half-bit time, ~50 kHz; the chip allows 500 kHz
// Module digit order: address 0..5 -> left-to-right position.  Most 6-digit
// modules are wired {2,1,0,5,4,3}, i.e. each group of three is reversed.  If
// your digits come out scrambled, change this table (use {0,1,2,3,4,5} for a
// module that is wired straight).
static const int TM_ORDER[6] = {2, 1, 0, 5, 4, 3};

// back-panel offset encoder: pin 1 = gnd, pins 2-5 = gpio 21,20,16,12
static const int ENC_PINS[4] = {21, 20, 16, 12};

static int chip = -1;          // lgpio gpiochip handle
static int spiFd = -1;         // spidev handle; -1 = bit-bang fallback
static uint32_t srOutput = 0;  // shadow of the shift register contents
static long slowHalfUs = 0;    // --slow: bit-bang half clock period, 0 = off
static struct timespec deadline; // multiplex timing, see waitUs()

static void sleepUs(long us) {
  struct timespec t = {us / 1000000L, (us % 1000000L) * 1000L};
  while (nanosleep(&t, &t) < 0 && errno == EINTR)
    ;
}

// Push srOutput to the 595s, MSB first, latched at the end.
static void srShift(void) {
  if (spiFd >= 0) {
    uint8_t tx[4] = {srOutput >> 24, srOutput >> 16, srOutput >> 8, srOutput};
    struct spi_ioc_transfer xfer = {
        .tx_buf = (unsigned long)tx,
        .len = sizeof tx,
        .speed_hz = SPI_HZ,
        .bits_per_word = 8,
    };
    if (ioctl(spiFd, SPI_IOC_MESSAGE(1), &xfer) < 0)
      perror("spi transfer");
    return;
  }
  // fallback: bit-bang on the same pins (much slower: ~0.3 ms per shift)
  lgGpioWrite(chip, SR_LATCH, 0);
  for (int bit = SR_BITS - 1; bit >= 0; --bit) {
    lgGpioWrite(chip, SR_DATA, (srOutput >> bit) & 1);
    if (slowHalfUs)
      sleepUs(slowHalfUs); // data setup
    lgGpioWrite(chip, SR_CLOCK, 1);
    if (slowHalfUs)
      sleepUs(slowHalfUs);
    lgGpioWrite(chip, SR_CLOCK, 0);
  }
  if (slowHalfUs)
    sleepUs(slowHalfUs);
  lgGpioWrite(chip, SR_LATCH, 1);
  // A slow shift takes milliseconds, while the 595 outputs hold the previous
  // image.  Start the next dwell/gap from now, so the shift doesn't eat it.
  if (slowHalfUs)
    clock_gettime(CLOCK_MONOTONIC, &deadline);
}

static void srWrite(uint32_t image) {
  srOutput = image;
  srShift();
}

static int openSpi(void) {
  int fd = open(SPI_DEV, O_RDWR);
  if (fd < 0)
    return -1;
  uint8_t mode = SPI_MODE_0, bits = 8;
  uint32_t hz = SPI_HZ;
  if (ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0 ||
      ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
      ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &hz) < 0) {
    close(fd);
    return -1;
  }
  return fd;
}

// Is the system clock synchronised?  Returns 0 when locked, non-zero otherwise
// (same convention ntpstat used).
//
// chronyd publishes its state to the kernel (it clears STA_UNSYNC once it is
// synchronised; this needs "rtcsync" in chrony.conf, which setup.sh enforces).
// Reading it with ntp_adjtime(modes=0) is a cheap, read-only syscall.
static int clockUnlocked(void) {
  struct timex tx = {0}; // modes == 0: query only, changes nothing
  int state = ntp_adjtime(&tx);
  return (state >= 0 && state != TIME_ERROR) ? 0 : 1;
}

// Read the 4-bit back-panel offset encoder (switches pull to ground).
// Returns `previous` if any pin can't be read, rather than a bogus offset.
static int readOffset(int previous) {
  int v[4];
  for (int i = 0; i < 4; i++) {
    v[i] = lgGpioRead(chip, ENC_PINS[i]);
    if (v[i] < 0)
      return previous;
  }
  // ENC_PINS = {21, 20, 16, 12} -> bits 3, 2, 1, 0
  return ~(v[0] << 3 | v[1] << 2 | v[2] << 1 | v[3] << 0) & 0x0f;
}

static volatile sig_atomic_t stopRequested = 0;
static void onSignal(int sig) {
  (void)sig;
  stopRequested = 1;
}

// ---- timing: absolute deadlines on CLOCK_MONOTONIC so jitter doesn't add up

static void tsAddUs(struct timespec *t, long us) {
  t->tv_nsec += us * 1000L;
  while (t->tv_nsec >= 1000000000L) {
    t->tv_nsec -= 1000000000L;
    t->tv_sec++;
  }
}

// Sleep until `us` after the previous deadline.  If we have fallen more than
// a refresh period behind (e.g. a long stall), resynchronise instead of
// rushing through the backlog.
static void waitUs(long us) {
  struct timespec now;
  tsAddUs(&deadline, us);
  clock_gettime(CLOCK_MONOTONIC, &now);
  long behindUs = (now.tv_sec - deadline.tv_sec) * 1000000L +
                  (now.tv_nsec - deadline.tv_nsec) / 1000L;
  if (behindUs > 3 * (DWELL_US + GAP_US)) {
    deadline = now;
    return;
  }
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL) ==
             EINTR &&
         !stopRequested)
    ;
}

static uint32_t digits(int upper, int lower) {
  return (uint32_t)(lower & 0xf) << SR_SHIFT_LOWER |
         (uint32_t)(upper & 0xf) << SR_SHIFT_UPPER;
}

// Light one digit pair for DWELL_US, then blank everything for GAP_US.
static void showPair(int anodeBit, int upper, int lower) {
  srWrite(digits(upper, lower) | 1u << anodeBit | 1u << SR_BIT_BLANKING);
  waitUs(DWELL_US);
  srWrite(0); // anode and segment current off
  waitUs(GAP_US);
}

// Load the aux latch U3 (blanking / lock LED / colon), with the display dark.
// U3 is a 4042: transparent while E is high, holds on E's falling edge.  Its
// data inputs sit behind 33k/1nF filters (R28-R31, C1-C4; tau ~33 us), so give
// them time to settle before the enable drops.  Without this, fast SPI writes
// latch stale flags and the display shows " .0 .0 .0".
static void loadAux(int flags) {
  uint32_t image = digits(flags, 0);
  srWrite(image); // present data, enable low
  waitUs(AUX_SETTLE_US);
  srWrite(image | 1u << SR_BIT_LATCH_U3); // enable high: transparent
  waitUs(AUX_SETTLE_US);
  srWrite(image); // enable falls: latch holds
  waitUs(AUX_SETTLE_US);
}

// Called when we are asked to stop: zero the aux latch and leave every
// shift register output low (CE0/latch idles high).
static void shutdownDisplay(void) {
  loadAux(0);
  srWrite(0);
}

// ---- test mode: clock --test [digit] [sec|min|hr]
// Shows the same digit in both places of each selected pair, using the normal
// multiplex timing so the tubes see their usual duty cycle.  Unselected pairs
// still get their time slot, but with the anode off.
//   clock --test            cycle 0-9 on every pair, 2 s per digit
//   clock --test 8          hold 8 on every pair
//   clock --test 1 sec      hold 1 on the seconds pair only
//   --slow[=US]             bit-bang the 595s instead of SPI, US microseconds
//                           per clock half-period (default 50)
// Stop the service first: sudo systemctl stop clock
#define TEST_STEP_S 2

static const struct {
  const char *name;
  int bit;
} PAIRS[3] = {
    {"sec", SR_BIT_SECONDS}, {"min", SR_BIT_MINUTES}, {"hr", SR_BIT_HOURS}};

static void showDark(void) {
  srWrite(0);
  waitUs(DWELL_US + GAP_US);
}

static int runTest(int holdDigit, int pairMask) {
  loadAux(BLANKING); // segment current enabled, lock LED and colon off
  int digit = holdDigit >= 0 ? holdDigit : 0;
  int lastDigit = -1;
  time_t stepStart = time(NULL);

  while (!stopRequested) {
    if (holdDigit < 0 && time(NULL) - stepStart >= TEST_STEP_S) {
      stepStart = time(NULL);
      digit = (digit + 1) % 10;
    }
    if (digit != lastDigit) {
      lastDigit = digit;
      printf("test: showing %d%d on", digit, digit);
      for (int i = 0; i < 3; i++)
        if (pairMask & 1 << i)
          printf(" %s", PAIRS[i].name);
      printf("\n");
    }
    for (int i = 0; i < 3; i++) {
      if (pairMask & 1 << i)
        showPair(PAIRS[i].bit, digit, digit);
      else
        showDark();
    }
  }
  return 0;
}

// Parse "--test [digit] [sec|min|hr]".  Returns 0 on success.
static int parseTestArgs(int argc, char **argv, int *holdDigit,
                         int *pairMask) {
  *holdDigit = -1;
  *pairMask = 7;
  for (int a = 2; a < argc; a++) {
    const char *s = argv[a];
    if (strcmp(s, "--slow") == 0) {
      slowHalfUs = 50;
      continue;
    }
    if (strncmp(s, "--slow=", 7) == 0) {
      char *end;
      slowHalfUs = strtol(s + 7, &end, 10);
      if (*end || slowHalfUs < 1 || slowHalfUs > 100000)
        return -1;
      continue;
    }
    if (s[0] >= '0' && s[0] <= '9' && s[1] == '\0') {
      *holdDigit = s[0] - '0';
      continue;
    }
    int found = 0;
    for (int i = 0; i < 3; i++)
      if (strcmp(s, PAIRS[i].name) == 0) {
        *pairMask = 1 << i;
        found = 1;
      }
    if (!found)
      return -1;
  }
  return 0;
}

// --slow needs the SPI pins as plain GPIOs, but the SPI driver owns CE0
// (GPIO 8) as its chip select.  Unbind the controller for the test and bind
// it again afterwards, which also puts GPIO 10/11 back in SPI mode.
#define SPI_DRV "/sys/bus/platform/drivers/spi-bcm2835"
static char spiCtrl[64]; // e.g. "3f204000.spi"; empty = nothing unbound

static int sysfsWrite(const char *path, const char *val) {
  FILE *f = fopen(path, "w");
  if (!f)
    return -1;
  int ok = fputs(val, f) >= 0;
  return (fclose(f) == 0 && ok) ? 0 : -1;
}

static void spiUnbind(void) {
  DIR *d = opendir(SPI_DRV);
  if (!d)
    return; // driver not loaded: pins are already free
  struct dirent *e;
  while ((e = readdir(d))) {
    size_t n = strlen(e->d_name);
    if (n > 4 && n < sizeof spiCtrl && strcmp(e->d_name + n - 4, ".spi") == 0) {
      strcpy(spiCtrl, e->d_name);
      break;
    }
  }
  closedir(d);
  if (!spiCtrl[0])
    fprintf(stderr, "note: no SPI controller bound to " SPI_DRV ".  If an "
            "earlier test was killed, restore it afterwards with\n"
            "  echo 3f204000.spi | sudo tee " SPI_DRV "/bind\n");
  if (spiCtrl[0] && sysfsWrite(SPI_DRV "/unbind", spiCtrl) < 0) {
    fprintf(stderr, "can't unbind %s (%s)\n", spiCtrl, strerror(errno));
    spiCtrl[0] = 0;
  } else if (spiCtrl[0]) {
    printf("unbound SPI controller %s for bit-banging\n", spiCtrl);
  }
}

static void spiRebind(void) {
  if (!spiCtrl[0])
    return;
  if (sysfsWrite(SPI_DRV "/bind", spiCtrl) < 0)
    fprintf(stderr, "can't rebind %s (%s): reboot to restore SPI\n", spiCtrl,
            strerror(errno));
  else
    printf("rebound SPI controller %s\n", spiCtrl);
}

// Run at real-time priority with memory locked so Linux scheduling and paging
// don't stretch a pair's dark time.  Not fatal if it fails (e.g. not root).
static void goRealtime(void) {
  struct sched_param sp = {.sched_priority = 50};
  if (sched_setscheduler(0, SCHED_FIFO, &sp) < 0)
    fprintf(stderr, "warning: SCHED_FIFO failed (%s)\n", strerror(errno));
  if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0)
    fprintf(stderr, "warning: mlockall failed (%s)\n", strerror(errno));
  prctl(PR_SET_TIMERSLACK, 1UL, 0, 0, 0);
}

static void lockLed(int on) {
  if (lockLedOk)
    lgGpioWrite(chip, LOCK_LED_GPIO, on ? 1 : 0);
}

// ---- TM1637 ---------------------------------------------------------------
static const uint8_t TM_FONT[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66,
                                    0x6d, 0x7d, 0x07, 0x7f, 0x6f};
#define TM_DP 0x80

static void tmDelay(void) { lguSleep(TM_BIT_US / 1e6); }
static void tmClk(int v) { lgGpioWrite(chip, TM_CLK, v); tmDelay(); }
static void tmDio(int v) { lgGpioWrite(chip, TM_DIO, v); tmDelay(); }

static void tmStart(void) { tmDio(1); tmClk(1); tmDio(0); tmClk(0); }
static void tmStop(void) { tmClk(0); tmDio(0); tmClk(1); tmDio(1); }

// Send a byte LSB first.  The chip pulls DIO low to ACK during the 9th clock;
// we keep driving DIO low then, so there is no contention and no need to
// turn the pin around.  The ACK is not checked.
static void tmByte(uint8_t b) {
  for (int i = 0; i < 8; i++) {
    tmDio((b >> i) & 1);
    tmClk(1);
    tmClk(0);
  }
  tmDio(0);
  tmClk(1);
  tmClk(0);
}

// pos[] is left-to-right segment data for the six digits.
static void tmShow(const uint8_t pos[6]) {
  uint8_t mem[6];
  for (int i = 0; i < 6; i++)
    mem[TM_ORDER[i]] = pos[i];
  tmStart(); tmByte(0x40); tmStop();           // auto-increment address
  tmStart(); tmByte(0xC0);                      // start at address 0
  for (int i = 0; i < 6; i++)
    tmByte(mem[i]);
  tmStop();
  tmStart(); tmByte(0x88 | (TM_BRIGHTNESS & 7)); tmStop(); // display on
}

static void tmOff(void) {
  tmStart(); tmByte(0x80); tmStop(); // display off
}

static int runTm1637(void) {
  if (lgGpioClaimOutput(chip, 0, TM_CLK, 1) < 0 ||
      lgGpioClaimOutput(chip, 0, TM_DIO, 1) < 0) {
    printf("ERROR! can't claim TM1637 gpio %d/%d %s %i\n", TM_CLK, TM_DIO,
           __FILE__, __LINE__);
    return -1;
  }
  printf("driving a TM1637 on GPIO %d (CLK) / %d (DIO)\n", TM_CLK, TM_DIO);

  // The VFD stays wired to the SPI pins.  Park it blank so no anode is left
  // lit at random by whatever the shift registers powered up holding.
  clock_gettime(CLOCK_MONOTONIC, &deadline);
  loadAux(0);
  srWrite(0);

  time_t lastSecond = (time_t)-1;
  int offset = 0;
  while (!stopRequested) {
    time_t now = time(NULL);
    if (now != lastSecond) {
      lastSecond = now;
      struct tm utc;
      gmtime_r(&now, &utc);
      offset = readOffset(offset);
      int hours = ((utc.tm_hour - offset) % 24 + 24) % 24;
      int v[6] = {hours / 10,       hours % 10,       utc.tm_min / 10,
                  utc.tm_min % 10, utc.tm_sec / 10, utc.tm_sec % 10};
      uint8_t seg[6];
      for (int i = 0; i < 6; i++)
        seg[i] = TM_FONT[v[i]];
      if (utc.tm_sec & 1) { // blinking colons
        seg[1] |= TM_DP;
        seg[3] |= TM_DP;
      }
      int locked = clockUnlocked() == 0;
      lockLed(locked);
      if (locked) // sync lock: dot on the last digit
        seg[5] |= TM_DP;
      tmShow(seg);
    }
    // wake ~20x a second to catch the next second boundary promptly
    struct timespec ts = {0, 50 * 1000000L};
    nanosleep(&ts, NULL);
  }
  tmOff();
  lockLed(0);
  return 0;
}

int main(int argc, char **argv) {
  setvbuf(stdout, NULL, _IOLBF, 0);

  // pick the display; strip --display from argv so the rest is unchanged
  const char *which = getenv("CLOCK_DISPLAY");
  for (int i = 1; i < argc;) {
    int n = 0;
    if (!strcmp(argv[i], "--display") && i + 1 < argc) {
      which = argv[i + 1];
      n = 2;
    } else if (!strncmp(argv[i], "--display=", 10)) {
      which = argv[i] + 10;
      n = 1;
    }
    if (!n) {
      i++;
      continue;
    }
    for (int j = i; j + n <= argc; j++)
      argv[j] = argv[j + n];
    argc -= n;
  }
  int useTm = 1; // default: tm1637
  if (which && *which) {
    if (!strcmp(which, "vfd"))
      useTm = 0;
    else if (strcmp(which, "tm1637")) {
      fprintf(stderr, "unknown display '%s' (use tm1637 or vfd)\n", which);
      return 2;
    }
  }

  int testMode = argc > 1 && strcmp(argv[1], "--test") == 0;
  int testDigit = -1, testPairs = 7;
  if ((argc > 1 && !testMode) ||
      (testMode && parseTestArgs(argc, argv, &testDigit, &testPairs) < 0)) {
    fprintf(stderr, "usage: %s [--display tm1637|vfd] [--test [0-9] [sec|min|hr] "
            "[--slow[=US]]]   (--test drives the VFD)\n",
            argv[0]);
    return 2;
  }

  chip = lgGpiochipOpen(GPIOCHIP);
  if (chip < 0) {
    printf("ERROR! can't open gpiochip%d (%s) %s %i\n", GPIOCHIP,
           lguErrorText(chip), __FILE__, __LINE__);
    return -1;
  }

  if (slowHalfUs) {
    spiUnbind();
    spiFd = -1;
    printf("slow bit-bang: %ld us per clock half-period (~%ld ms per shift)\n",
           slowHalfUs, (2 * SR_BITS + 1) * slowHalfUs / 1000);
  } else {
    spiFd = openSpi();
  }
  if (slowHalfUs) {
    if (lgGpioClaimOutput(chip, 0, SR_DATA, 0) < 0 ||
        lgGpioClaimOutput(chip, 0, SR_CLOCK, 0) < 0 ||
        lgGpioClaimOutput(chip, 0, SR_LATCH, 1) < 0) {
      printf("ERROR! can't claim shift register pins %s %i\n", __FILE__,
             __LINE__);
      lgGpiochipClose(chip);
      spiRebind();
      return -1;
    }
  } else if (spiFd >= 0) {
    printf("driving the display over %s at %d Hz\n", SPI_DEV, SPI_HZ);
  } else {
    printf("WARNING: can't open %s (%s); bit-banging GPIO instead.\n"
           "Enable SPI (dtparam=spi=on) for a brighter, steadier display.\n",
           SPI_DEV, strerror(errno));
    // shift register outputs: data/clock low, latch idles high
    if (lgGpioClaimOutput(chip, 0, SR_DATA, 0) < 0 ||
        lgGpioClaimOutput(chip, 0, SR_CLOCK, 0) < 0 ||
        lgGpioClaimOutput(chip, 0, SR_LATCH, 1) < 0) {
      printf("ERROR! can't claim shift register pins %s %i\n", __FILE__,
             __LINE__);
      return -1;
    }
  }

  // setup the encoder on the back (inputs with pull-ups)
  for (int i = 0; i < 4; i++) {
    if (lgGpioClaimInput(chip, LG_SET_PULL_UP, ENC_PINS[i]) < 0) {
      printf("ERROR! can't claim encoder gpio %d %s %i\n", ENC_PINS[i],
             __FILE__, __LINE__);
      lgGpiochipClose(chip);
      spiRebind();
      return -1;
    }
  }

  if (lgGpioClaimOutput(chip, 0, LOCK_LED_GPIO, 0) < 0)
    fprintf(stderr, "warning: can't claim lock LED gpio %d\n", LOCK_LED_GPIO);
  else
    lockLedOk = 1;

  printf("RTC to derive True Time 60-DC display\n");

  // exit cleanly on systemctl stop/restart, reboot, ctrl-c or hangup
  struct sigaction sa = {0};
  sa.sa_handler = onSignal; // no SA_RESTART: interrupt sleeps promptly
  sigemptyset(&sa.sa_mask);
  sigaction(SIGTERM, &sa, NULL);
  sigaction(SIGINT, &sa, NULL);
  sigaction(SIGHUP, &sa, NULL); // terminal closed: still clean up / rebind SPI

  goRealtime();

  if (testMode)
    useTm = 0; // --test is a VFD tool

  if (useTm) {
    int rc = runTm1637();
    if (spiFd >= 0)
      close(spiFd);
    lgGpiochipClose(chip);
    return rc;
  }

  if (testMode) {
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    runTest(testDigit, testPairs);
    shutdownDisplay();
    if (spiFd >= 0)
      close(spiFd);
    lgGpiochipClose(chip); // releases the bit-bang pins
    spiRebind();
    return 0;
  }

  time_t lastSecond = (time_t)-1;
  int offset = 0; // hours offset from the back-panel encoder
  clock_gettime(CLOCK_MONOTONIC, &deadline);

  while (!stopRequested) {
    time_t now = time(NULL);
    struct tm utc;
    gmtime_r(&now, &utc);

    // once a second: offset switches, lock LED, blinking colon
    if (now != lastSecond) {
      lastSecond = now;
      offset = readOffset(offset);
      int flags = BLANKING;
      int locked = clockUnlocked() == 0;
      lockLed(locked);
      if (locked)
        flags |= LOCK;
      if (utc.tm_sec & 1)
        flags |= DOTS;
      loadAux(flags);
    }

    int hours = ((utc.tm_hour - offset) % 24 + 24) % 24;

    showPair(SR_BIT_SECONDS, utc.tm_sec / 10, utc.tm_sec % 10);
    showPair(SR_BIT_MINUTES, utc.tm_min / 10, utc.tm_min % 10);
    showPair(SR_BIT_HOURS, hours / 10, hours % 10);
  }

  shutdownDisplay();
  lockLed(0);
  if (spiFd >= 0)
    close(spiFd);
  lgGpiochipClose(chip);
  return 0;
}
