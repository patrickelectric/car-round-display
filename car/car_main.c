/* Car gauges for the ESP32-2424S012 round display, reading a Vgate iCar Pro
 * BLE 4.0 (ELM327).
 *
 * Engine page: ethanol, oil pressure, km/L since the engine started, oil
 * temperature, ignition timing and knock.
 * Boost page: MAP minus barometric pressure in cbar.
 */

#include <nuttx/config.h>

#include <ctype.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <nuttx/input/buttons.h>

#include <lvgl/lvgl.h>

#include "netutils/netlib.h"
#include "nimble/nimble_npl.h"
#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "host/util/util.h"

#define SCREEN_SIZE         274 /* Bigger than the display, edges are cut */
#define SCALE_PAD           15  /* LVGL 8 theme padding + border at 130 DPI */
#define SCALE_RADIUS        (SCREEN_SIZE / 2 - SCALE_PAD)
#define FRAME_PERIOD_MS     16  /* ~60 fps */
#define NEEDLE_LENGTH       75  /* Short of the labels */
#define NEEDLE_START        (CENTER_SIZE / 2)
#define NEEDLE_WIDTH        4
#define CENTER_SIZE         80
#define SCALE_MIN           -60
#define SCALE_MAX           150
#define SCALE_ANGLE         270
#define SCALE_ROTATION      90  /* Start at the bottom */
#define RESPONSE_TIMEOUT_MS 3000
#define TRIP_PERIOD_MS      1000 /* km/L is integrated, needs more samples */
#define SLOW_PERIOD_MS      5000
#define ECU_VOLTAGE_MS      2000 /* Without it, the adapter is asked */
#define GROUP_PIDS          6   /* Most PIDs in a request, SAE J1979 */
#define ENGINE_ECU          "7E8"
#define GAUGE_SIZE          64  /* Engine page arc gauges */
#define GAUGE_WIDTH         6
#define GAUGE_STEPS         100
#define GAUGE_COLUMN        38  /* Gauge centers from the screen center */
#define GAUGE_ROW           70
#define EDGE_ANGLE          45  /* Side arcs, above and below the horizontal */
#define EDGE_TEXT           92  /* Side values from the screen center */
#define LAMBDA_END_X        85  /* AIR and FUEL, toward the lambda arc ends */
#define LAMBDA_END_Y        53
#define TRIP_GAP_MS         5000 /* Longer gaps between speed samples skipped */
#define ENGINE_L            0.999f /* Displacement, for the air flow estimate */
#define TRIP_MIN_L          0.01f /* Fuel used before showing km/L */

#define BUTTON_DEBOUNCE_MS  30  /* Button state held this long to count */

/* The USB console is slow enough to delay the requests */

#ifdef CONFIG_CAR_LOG_OBD
#  define obd_log(...)      printf(__VA_ARGS__)
#else
#  define obd_log(...)      ((void)0)
#endif

#define countof(a)          (sizeof(a) / sizeof((a)[0]))

void ble_hci_sock_ack_handler(void *param);

/* e7810a71-73ae-499d-8c15-faa9aef0c3f2, a single characteristic
 * bef8d6c9-9c21-4c9e-b632-bd58c1009f9f is used for read and write
 */

static const ble_uuid128_t g_svc_uuid = BLE_UUID128_INIT(
  0xf2, 0xc3, 0xf0, 0xae, 0xa9, 0xfa, 0x15, 0x8c,
  0x9d, 0x49, 0xae, 0x73, 0x71, 0x0a, 0x81, 0xe7);
static const ble_uuid128_t g_chr_uuid = BLE_UUID128_INIT(
  0x9f, 0x9f, 0x00, 0xc1, 0x58, 0xbd, 0x32, 0xb6,
  0x9e, 0x4c, 0x21, 0x9c, 0xc9, 0xd6, 0xf8, 0xbe);

static const char *g_init[] =
{
  "ATZ",   /* Reset */
  "ATE0",  /* Echo off */
  "ATL0",  /* Linefeeds off */
  "ATS0",  /* Spaces off */
  "ATH1",  /* Headers on, to tell the ECUs apart */
  "ATSP6", /* ISO 15765-4 CAN (11 bit ID, 500 kbaud) */
  "0100",  /* Simple readiness command */
};

struct poll_s
{
  int pid;              /* Skipped once the ECU says it is not supported,
                         * -1 for the battery voltage, read by the adapter */
  size_t size;          /* Data bytes in the response */
  uint32_t period;      /* ms between requests, 0 for as fast as possible */
};

static const struct poll_s g_boost_poll[] =
{
  { 0x0b, 1 },          /* MAP (Manifold Absolute Pressure) */
  { 0x33, 1 },          /* Barometric pressure */
};

/* PIDs 0x00, 0x20 and 0x40 are the supported PID bitmaps, asked until the
 * ECU answers them, it may still be off when the adapter connects.
 */

static const struct poll_s g_engine_poll[] =
{
  { 0x00, 4 },
  { 0x20, 4 },
  { 0x40, 4 },
  { 0x44, 2 },          /* Commanded equivalence ratio */
  { 0x34, 4 },          /* Bank 1 sensor 1 wideband O2, equivalence ratio */
  { 0x24, 4 },          /* Same, on ECUs with the voltage variant */
  { 0x0e, 1 },          /* Timing advance */
  { 0x42, 2 },          /* Control module voltage */
  { -1, 0 },            /* Battery voltage, when the ECU does not give it */
  { 0x0d, 1, TRIP_PERIOD_MS }, /* Vehicle speed */
  { 0x5e, 2, TRIP_PERIOD_MS }, /* Engine fuel rate */
  { 0x10, 2, TRIP_PERIOD_MS }, /* MAF air flow rate, without fuel rate */
  { 0x0c, 2, TRIP_PERIOD_MS }, /* Engine speed, with the load without MAF */
  { 0x43, 2, TRIP_PERIOD_MS }, /* Absolute load */
  { 0x52, 1, SLOW_PERIOD_MS }, /* Ethanol fuel % */
  { 0x5c, 1, SLOW_PERIOD_MS }, /* Engine oil temperature */
  { 0x1f, 2, SLOW_PERIOD_MS }, /* Run time since engine start */
};

#define NINIT countof(g_init)

enum
{
  M_ETHANOL,
  M_OIL_PRESSURE,
  M_KML,
  M_OIL_TEMP,
  M_TIMING,
  M_KNOCK,
  M_LAMBDA,             /* Left edge */
  M_BATTERY,            /* Right edge */
  NMETRICS
};

struct gauge_s
{
  const char *name;     /* Name and unit, below the value */
  float min;
  float max;
  float low;            /* Arc in low_color below it */
  float high;           /* Arc in high_color above it */
  lv_palette_t low_color;
  lv_palette_t color;
  int decimals;         /* 0 to 2 */
  const lv_font_t *name_font; /* Montserrat 10 when NULL */
  lv_palette_t high_color;    /* Red when not set */
  const lv_image_dsc_t *name_image; /* Instead of the name */
  lv_obj_t *arc;
  lv_obj_t *value;
  float shown;
};

/* "λ" is not in the LVGL fonts, rendered from Noto Sans Medium at 15 px.
 * The A8 image decoder gives no image on this LVGL build, the alpha is
 * painted into an ARGB8888 image instead.
 */

#define LAMBDA_W            9
#define LAMBDA_H            11

static const uint8_t g_lambda_alpha[LAMBDA_W * LAMBDA_H] =
{
  0xe1, 0xf4, 0xbb, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x42, 0x59, 0xde, 0xd8, 0x04, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x43, 0xff, 0x5a, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x14, 0xfe, 0xc1, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x6f, 0xf3, 0xff, 0x27, 0x00, 0x00, 0x00,
  0x00, 0x00, 0xd0, 0x90, 0xf2, 0x8d, 0x00, 0x00, 0x00,
  0x00, 0x32, 0xff, 0x42, 0xa1, 0xeb, 0x06, 0x00, 0x00,
  0x00, 0x93, 0xee, 0x05, 0x40, 0xff, 0x58, 0x00, 0x00,
  0x07, 0xed, 0x9f, 0x00, 0x01, 0xe1, 0xbe, 0x00, 0x00,
  0x56, 0xff, 0x4c, 0x00, 0x00, 0x86, 0xff, 0x5f, 0x02,
  0xb7, 0xf2, 0x07, 0x00, 0x00, 0x1c, 0xd7, 0xf0, 0x06,
};

static uint32_t g_lambda_argb[LAMBDA_W * LAMBDA_H];

static const lv_image_dsc_t g_lambda_image =
{
  .header =
    {
      .magic = LV_IMAGE_HEADER_MAGIC,
      .cf = LV_COLOR_FORMAT_ARGB8888,
      .w = LAMBDA_W,
      .h = LAMBDA_H,
      .stride = LAMBDA_W * 4,
    },
  .data_size = sizeof(g_lambda_argb),
  .data = (const uint8_t *)g_lambda_argb,
};

/* Two columns and three rows in this order, then the two side arcs */

static struct gauge_s g_gauges[NMETRICS] =
{
  [M_ETHANOL] =
    {
      "ETH %", 0, 100, 0, 100, LV_PALETTE_AMBER, LV_PALETTE_AMBER, 0
    },
  [M_OIL_PRESSURE] =
    {
      "OIL bar", 0, 8, 1, 8, LV_PALETTE_RED, LV_PALETTE_GREEN, 1
    },
  [M_KML] =
    {
      "km/L", 0, 25, 0, 25, LV_PALETTE_GREEN, LV_PALETTE_GREEN, 1
    },
  [M_OIL_TEMP] =
    {
      "OIL °C", 40, 150, 70, 125, LV_PALETTE_BLUE, LV_PALETTE_GREEN, 0
    },
  [M_TIMING] =
    {
      "IGN °", -10, 50, -10, 50, LV_PALETTE_CYAN, LV_PALETTE_CYAN, 0
    },
  [M_KNOCK] =
    {
      "KNOCK °", 0, 10, 0, 2, LV_PALETTE_GREEN, LV_PALETTE_GREEN, 1,
      &lv_font_montserrat_8 /* Wider than the opening at 10 */
    },
  [M_LAMBDA] =
    {
      NULL, 0.6f, 1.4f, 0.9f, 1.1f, LV_PALETTE_AMBER, LV_PALETTE_GREEN, 2,
      NULL, LV_PALETTE_BLUE, &g_lambda_image /* Rich, stoich and lean */
    },
  [M_BATTERY] =
    {
      "BAT V", 8, 16, 12, 15, LV_PALETTE_ORANGE, LV_PALETTE_GREEN, 1
    },
};

static uint8_t g_own_addr_type;
static uint16_t g_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t g_svc_start;
static uint16_t g_svc_end;
static uint16_t g_chr;
static uint8_t g_chr_props;
static uint16_t g_cccd;

static volatile bool g_ready;   /* Subscribed, commands can be sent */
static volatile bool g_waiting; /* Waiting for the '>' prompt */
static volatile int g_boost;    /* MAP - barometric pressure, kPa == cbar */

/* NAN until the ECU answers, oil pressure and knock have no standard OBD-II
 * PID and stay NAN.
 */

static volatile float g_metric[NMETRICS] =
{
  [0 ... NMETRICS - 1] = NAN
};

static uint8_t g_pids[32];      /* Supported PIDs, bit 0x80 >> (pid % 8) */
static uint8_t g_pids_known;    /* Bit n: bitmap of PIDs n * 0x20 + 1.. read */
static float g_fuel_lph = NAN;  /* Fuel rate, L/h */
static float g_lambda = 1;      /* Commanded equivalence ratio */
static uint32_t g_ecu_voltage;  /* Tick of the last control module voltage */
static float g_trip_km;
static float g_trip_l;

static lv_obj_t *g_scale;
static lv_obj_t *g_needle;
static lv_obj_t *g_value;
static lv_obj_t *g_bluetooth;
static lv_obj_t *g_boost_screen;
static lv_obj_t *g_engine_screen;
static bool g_boost_page;
static int g_button = -1;

/* ELM327 */

static int hex_byte(const char *s)
{
  char hex[3] = { s[0], s[1], '\0' };

  return strtol(hex, NULL, 16);
}

static void set_metric(int metric, float value)
{
#ifndef CONFIG_CAR_DEMO
  g_metric[metric] = value;
#endif
}

static bool pids_known(int pid)
{
  return g_pids_known & (1 << (((pid - 1) & ~0x1f) / 0x20));
}

/* Unknown PIDs are supported until the ECU says otherwise */

static bool pid_supported(int pid)
{
  return !pids_known(pid) || (g_pids[pid / 8] & (0x80 >> (pid % 8)));
}

static bool pid_has(int pid)
{
  return pids_known(pid) && pid_supported(pid);
}

static void handle_pids(int base, const uint8_t *data)
{
  for (int n = 0; n < 32; n++)
    {
      int pid = base + n + 1;

      if (pid <= 0xff && (data[n / 8] & (0x80 >> (n % 8))))
        {
          g_pids[pid / 8] |= 0x80 >> (pid % 8);
        }
    }

  g_pids_known |= 1 << (base / 0x20);
}

static void handle_boost(int pid, const uint8_t *data)
{
  static int map;
  static int baro;

  if (pid == 0x0b)
    {
      map = data[0];
    }
  else if (pid == 0x33)
    {
      baro = data[0];
    }
  else
    {
      return;
    }

#ifndef CONFIG_CAR_DEMO
  g_boost = map - baro;
#endif
}

/* Stoichiometric air-fuel ratio and density go linearly from gasoline
 * (14.7, 745 g/L) to ethanol (9.0, 789 g/L).
 */

static float ethanol(void)
{
  return isnan(g_metric[M_ETHANOL]) ? 0 : g_metric[M_ETHANOL] / 100;
}

static float stoich_afr(void)
{
  return 14.7f - 5.7f * ethanol();
}

static float maf_to_lph(float maf)
{
  float lambda = g_lambda > 0.5f && g_lambda < 2 ? g_lambda : 1;

  return maf / (stoich_afr() * lambda) * 3600 / (745 + 44 * ethanol());
}

/* The absolute load is the air per intake stroke, relative to a cylinder full
 * of air at 1.184 g/L. All the cylinders fill once every two turns.
 *
 * shortcut: counts fuel while it is cut on deceleration, use the fuel system
 * status (PID 0x03) once a driving log shows how this ECU reports it.
 */

static float load_to_maf(float load, float rpm)
{
  return load * 1.184f * ENGINE_L * rpm / 120;
}

static void trip_reset(void)
{
  g_trip_km = 0;
  g_trip_l = 0;
  set_metric(M_KML, NAN);
}

/* km/L since the engine started, from the speed and the last fuel rate */

static void trip_add(int speed)
{
  static uint32_t last;
  static uint32_t shown;
  uint32_t now = lv_tick_get();
  uint32_t dt = now - last;

  if (last != 0 && dt < TRIP_GAP_MS && !isnan(g_fuel_lph))
    {
      g_trip_km += speed * dt / 3600000.0f;
      g_trip_l += g_fuel_lph * dt / 3600000.0f;
    }

  last = now;

  if (g_trip_l > TRIP_MIN_L && now - shown >= SLOW_PERIOD_MS)
    {
      shown = now;
      set_metric(M_KML, g_trip_km / g_trip_l);
    }
}

static void handle_engine(int pid, const uint8_t *data, size_t n)
{
  static int runtime;
  static float rpm;
  int word = n > 1 ? (data[0] << 8) | data[1] : -1;

  switch (pid)
    {
      case 0x0d:
        trip_add(data[0]);
        break;

      case 0x5e:
        if (word >= 0)
          {
            g_fuel_lph = word / 20.0f;
          }
        break;

      case 0x10:
        if (word >= 0 && !pid_has(0x5e))
          {
            g_fuel_lph = maf_to_lph(word / 100.0f);
          }
        break;

      case 0x0c:
        if (word >= 0)
          {
            rpm = word / 4.0f;
          }
        break;

      case 0x43:
        if (word >= 0 && !pid_has(0x5e) && !pid_has(0x10))
          {
            g_fuel_lph = maf_to_lph(load_to_maf(word / 255.0f, rpm));
          }
        break;

      case 0x44:
        if (word >= 0)
          {
            g_lambda = word * 2 / 65536.0f;

            /* Commanded, when there is no wideband O2 sensor */

            if (!pid_has(0x34) && !pid_has(0x24))
              {
                set_metric(M_LAMBDA, g_lambda);
              }
          }
        break;

      case 0x24:
      case 0x34:
        if (word >= 0)
          {
            set_metric(M_LAMBDA, word * 2 / 65536.0f);
          }
        break;

      case 0x0e:
        set_metric(M_TIMING, data[0] / 2.0f - 64);
        break;

      case 0x42:
        if (word >= 0)
          {
            g_ecu_voltage = lv_tick_get();
            set_metric(M_BATTERY, word / 1000.0f);
          }
        break;

      case 0x52:
        set_metric(M_ETHANOL, data[0] * 100 / 255.0f);
        break;

      case 0x5c:
        set_metric(M_OIL_TEMP, data[0] - 40);
        break;

      case 0x1f:

        /* The run time goes back to 0 when the engine starts again */

        if (word >= 0)
          {
            if (word < runtime)
              {
                trip_reset();
              }

            runtime = word;
          }
        break;
    }
}

static size_t poll_size(const struct poll_s *poll, size_t npoll, int pid)
{
  for (size_t i = 0; i < npoll; i++)
    {
      if (poll[i].pid == pid)
        {
          return poll[i].size;
        }
    }

  return 0;
}

/* Both pages, a response can arrive just after the page changed */

static size_t pid_size(int pid)
{
  size_t size;

  if (pid % 0x20 == 0)
    {
      return 4;
    }

  size = poll_size(g_boost_poll, countof(g_boost_poll), pid);
  return size ? size : poll_size(g_engine_poll, countof(g_engine_poll), pid);
}

/* 0x41 and then each PID followed by its data */

static void handle_message(const uint8_t *msg, size_t len)
{
  size_t size;

  if (len == 0 || msg[0] != 0x41)
    {
      return;
    }

  for (size_t i = 1; i < len; i += 1 + size)
    {
      int pid = msg[i];
      const uint8_t *data = &msg[i + 1];

      size = pid_size(pid);
      if (size == 0 || i + 1 + size > len)
        {
          return;
        }

      if (pid % 0x20 == 0)
        {
          handle_pids(pid, data);
        }
      else
        {
          handle_boost(pid, data);
          handle_engine(pid, data, size);
        }
    }
}

/* ISO 15765-2, responses over 7 bytes are split in multiple frames */

static void handle_frame(const uint8_t *frame, size_t n)
{
  static uint8_t msg[64];
  static size_t total;  /* 0 when no message is being received */
  static size_t len;
  static int sequence;
  size_t low = frame[0] & 0x0f;

  switch (frame[0] >> 4)
    {
      case 0:
        handle_message(&frame[1], LV_MIN(low, n - 1));
        break;

      case 1:
        total = low << 8 | frame[1];
        if (n < 8 || total < 8 || total > sizeof(msg))
          {
            total = 0;
            break;
          }

        len = n - 2;
        memcpy(msg, &frame[2], len);
        sequence = 1;
        break;

      case 2:
        if (total == 0 || low != sequence)
          {
            total = 0;  /* Lost frame */
            break;
          }

        sequence = (sequence + 1) % 16;
        n = LV_MIN(n - 1, total - len);
        memcpy(&msg[len], &frame[1], n);
        len += n;
        if (len == total)
          {
            total = 0;
            handle_message(msg, len);
          }
        break;
    }
}

static void handle_line(const char *line)
{
  uint8_t frame[8] = { 0 };
  size_t len = strlen(line);
  size_t header = strlen(ENGINE_ECU);
  size_t n;

  obd_log("< %s\n", line);

  /* ATRV answers like "12.6V" */

  if (len > 1 && isdigit(line[0]) && line[len - 1] == 'V')
    {
      char *end;
      long volts = strtol(line, &end, 10);

      set_metric(M_BATTERY, volts + (end[0] == '.' && isdigit(end[1]) ?
                                     (end[1] - '0') / 10.0f : 0));
      return;
    }

  if (strncmp(line, ENGINE_ECU, header) != 0 || len < header + 4 ||
      (len - header) % 2 != 0)
    {
      return;
    }

  n = LV_MIN((len - header) / 2, sizeof(frame));
  for (size_t i = 0; i < n; i++)
    {
      frame[i] = hex_byte(line + header + 2 * i);
    }

  handle_frame(frame, n);
}

/* A response can be split in multiple notifications, accumulate lines until
 * the '>' prompt.
 */

static void handle_notify(struct os_mbuf *om)
{
  static char line[64];
  static size_t len;
  static uint8_t buf[256]; /* Grouped responses of all the ECUs */
  int n = OS_MBUF_PKTLEN(om);

  n = n < sizeof(buf) ? n : sizeof(buf);
  os_mbuf_copydata(om, 0, n, buf);

  for (int i = 0; i < n; i++)
    {
      char c = buf[i];

      if (c == '\r' || c == '\n' || c == '>')
        {
          if (len > 0)
            {
              line[len] = '\0';
              handle_line(line);
              len = 0;
            }

          if (c == '>')
            {
              g_waiting = false;
            }
        }
      else if (c != ' ' && isprint(c) && len < sizeof(line) - 1)
        {
          line[len++] = c;
        }
    }
}

static bool poll_skip(int pid)
{
  if (pid < 0)
    {
      return g_ecu_voltage != 0 &&
             lv_tick_elaps(g_ecu_voltage) < ECU_VOLTAGE_MS;
    }

  if (pid % 0x20 == 0)
    {
      /* Supported PIDs bitmap, the previous bitmap says if it exists */

      return (g_pids_known & (1 << (pid / 0x20))) ||
             (pid != 0 && !pid_supported(pid));
    }

  if (pid == 0x10 && pid_has(0x5e))
    {
      return true;      /* The fuel rate is read directly */
    }

  if ((pid == 0x0c || pid == 0x43) && (pid_has(0x5e) || pid_has(0x10)))
    {
      return true;
    }

  if (pid == 0x24 && pid_has(0x34))
    {
      return true;
    }

  if (pid == 0x44 && pid_has(0x5e) && (pid_has(0x34) || pid_has(0x24)))
    {
      return true;      /* Needed for neither the fuel rate nor lambda */
    }

  return !pid_supported(pid);
}

/* Next request of the page shown, with as many PIDs as possible, empty when
 * this car supports nothing. The bitmaps go alone, they say which PIDs come
 * after them.
 */

static void poll_request(char *buf, size_t size)
{
  static size_t next;
  static uint32_t last[2][countof(g_engine_poll)]; /* Engine, boost */
  const struct poll_s *poll = g_boost_page ? g_boost_poll : g_engine_poll;
  size_t npoll = g_boost_page ? countof(g_boost_poll) :
                                countof(g_engine_poll);
  uint32_t *sent = last[g_boost_page];
  size_t count = 0;
  size_t len = 0;

  buf[0] = '\0';
  next %= npoll;        /* The page may have changed */
  for (size_t i = 0; i < npoll && count < GROUP_PIDS; i++)
    {
      int pid = poll[next].pid;
      bool alone = pid < 0 || pid % 0x20 == 0;

      if (!poll_skip(pid) && lv_tick_elaps(sent[next]) >= poll[next].period)
        {
          if (alone && count > 0)
            {
              return;
            }

          if (pid < 0)
            {
              snprintf(buf, size, "ATRV");
            }
          else
            {
              len += snprintf(buf + len, size - len, count ? "%02X" : "01%02X",
                              pid);
            }

          sent[next] = lv_tick_get();
          count = alone ? GROUP_PIDS : count + 1;
        }

      next = (next + 1) % npoll;
    }
}

/* Genuine ELM327 aborts the current command if anything is received before
 * the '>' prompt, send one command at a time.
 */

static void obd_poll(void)
{
  static size_t step;
  static uint32_t sent;
  char command[16];
  char buf[17];
  int n;

  if (!g_ready)
    {
      step = 0;
      memset(g_pids, 0, sizeof(g_pids));
      g_pids_known = 0;
      return;
    }

  if (g_waiting)
    {
      if (lv_tick_elaps(sent) < RESPONSE_TIMEOUT_MS)
        {
          return;
        }

      /* A busy adapter drops the first characters, what is left of a request
       * could be another service, ATZ is safe.
       */

      step = 0;
    }

  if (step < NINIT)
    {
      snprintf(command, sizeof(command), "%s", g_init[step++]);
    }
  else
    {
      poll_request(command, sizeof(command));
      if (command[0] == '\0')
        {
          return;       /* Nothing this car supports */
        }
    }

  obd_log("> %s\n", command);
  n = snprintf(buf, sizeof(buf), "%s\r", command);
  g_waiting = true;
  sent = lv_tick_get();

  if (g_chr_props & BLE_GATT_CHR_PROP_WRITE_NO_RSP)
    {
      ble_gattc_write_no_rsp_flat(g_conn, g_chr, buf, n);
    }
  else
    {
      ble_gattc_write_flat(g_conn, g_chr, buf, n, NULL, NULL);
    }
}

/* BLE central */

/* Every request waits for the connection interval, twice. The default is 30 to
 * 50 ms.
 */

static const struct ble_gap_conn_params g_conn_params =
{
  .scan_itvl = 0x0010,
  .scan_window = 0x0010,
  .itvl_min = BLE_GAP_CONN_ITVL_MS(7.5),
  .itvl_max = BLE_GAP_CONN_ITVL_MS(15),
  .latency = BLE_GAP_INITIAL_CONN_LATENCY,
  .supervision_timeout = BLE_GAP_INITIAL_SUPERVISION_TIMEOUT,
  .min_ce_len = BLE_GAP_INITIAL_CONN_MIN_CE_LEN,
  .max_ce_len = BLE_GAP_INITIAL_CONN_MAX_CE_LEN,
};

static int gap_event(struct ble_gap_event *event, void *arg);

static void scan(void)
{
  struct ble_gap_disc_params params =
  {
    .filter_duplicates = 1,
  };

  printf("Scanning for OBD device...\n");
  ble_gap_disc(g_own_addr_type, BLE_HS_FOREVER, &params, gap_event, NULL);
}

static void drop(uint16_t conn)
{
  ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
}

static bool is_obd(const struct ble_hs_adv_fields *fields)
{
  char name[32];
  int len = fields->name_len < sizeof(name) - 1 ?
            fields->name_len : sizeof(name) - 1;

  for (int i = 0; i < len; i++)
    {
      name[i] = tolower(fields->name[i]);
    }

  name[len] = '\0';

  if (strstr(name, "vlink") || strstr(name, "vgate") || strstr(name, "obd"))
    {
      return true;
    }

  for (int i = 0; i < fields->num_uuids128; i++)
    {
      if (ble_uuid_cmp(&fields->uuids128[i].u, &g_svc_uuid.u) == 0)
        {
          return true;
        }
    }

  return false;
}

static int on_subscribe(uint16_t conn, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg)
{
  if (error->status != 0)
    {
      drop(conn);
      return 0;
    }

  printf("Connected to OBD device\n");
  g_waiting = false;
  g_ready = true;
  return 0;
}

static int on_dsc(uint16_t conn, const struct ble_gatt_error *error,
                  uint16_t chr_val_handle, const struct ble_gatt_dsc *dsc,
                  void *arg)
{
  static const uint8_t notify_on[2] = { 1, 0 };

  if (error->status == 0)
    {
      if (g_cccd == 0 &&
          ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16)
        {
          g_cccd = dsc->handle;
        }

      return 0;
    }

  if (error->status == BLE_HS_EDONE && g_cccd != 0)
    {
      ble_gattc_write_flat(conn, g_cccd, notify_on, sizeof(notify_on),
                           on_subscribe, NULL);
    }
  else
    {
      drop(conn);
    }

  return 0;
}

static int on_chr(uint16_t conn, const struct ble_gatt_error *error,
                  const struct ble_gatt_chr *chr, void *arg)
{
  if (error->status == 0)
    {
      g_chr = chr->val_handle;
      g_chr_props = chr->properties;
      return 0;
    }

  if (error->status == BLE_HS_EDONE && g_chr != 0)
    {
      ble_gattc_disc_all_dscs(conn, g_chr, g_svc_end, on_dsc, NULL);
    }
  else
    {
      drop(conn);
    }

  return 0;
}

static int on_svc(uint16_t conn, const struct ble_gatt_error *error,
                  const struct ble_gatt_svc *svc, void *arg)
{
  if (error->status == 0)
    {
      g_svc_start = svc->start_handle;
      g_svc_end = svc->end_handle;
      return 0;
    }

  if (error->status == BLE_HS_EDONE && g_svc_end != 0)
    {
      ble_gattc_disc_chrs_by_uuid(conn, g_svc_start, g_svc_end,
                                  &g_chr_uuid.u, on_chr, NULL);
    }
  else
    {
      printf("Failed to find OBD service\n");
      drop(conn);
    }

  return 0;
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
  struct ble_hs_adv_fields fields;

  switch (event->type)
    {
      case BLE_GAP_EVENT_DISC:
        if (ble_hs_adv_parse_fields(&fields, event->disc.data,
                                    event->disc.length_data) != 0 ||
            !is_obd(&fields))
          {
            return 0;
          }

        printf("Found OBD device, connecting...\n");
        ble_gap_disc_cancel();
        if (ble_gap_connect(g_own_addr_type, &event->disc.addr, 5000,
                            &g_conn_params, gap_event, NULL) != 0)
          {
            scan();
          }

        return 0;

      case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0)
          {
            printf("Connection failed: %d\n", event->connect.status);
            scan();
            return 0;
          }

        g_conn = event->connect.conn_handle;
        g_svc_start = g_svc_end = g_chr = g_cccd = 0;
        ble_gattc_disc_svc_by_uuid(g_conn, &g_svc_uuid.u, on_svc, NULL);
        return 0;

      case BLE_GAP_EVENT_DISCONNECT:
        printf("Disconnected: %d\n", event->disconnect.reason);
        g_ready = false;
        g_conn = BLE_HS_CONN_HANDLE_NONE;
        scan();
        return 0;

      case BLE_GAP_EVENT_NOTIFY_RX:
        handle_notify(event->notify_rx.om);
        return 0;
    }

  return 0;
}

static void on_sync(void)
{
  ble_hs_util_ensure_addr(0);
  ble_hs_id_infer_auto(0, &g_own_addr_type);
  scan();
}

static void *hci_task(void *arg)
{
  ble_hci_sock_ack_handler(arg);
  return NULL;
}

static void *host_task(void *arg)
{
  nimble_port_run();
  return NULL;
}

/* Screen */

/* Only the part outside the center circle is drawn, and the line object is
 * kept at the needle bounding box, so a move redraws a small area instead of
 * everything between the screen corner and the needle tip.
 */

static void set_needle(int32_t value)
{
  static lv_point_precise_t points[2];
  int32_t center = lv_display_get_horizontal_resolution(NULL) / 2;
  int32_t angle;
  int32_t cos;
  int32_t sin;
  int32_t x[2];
  int32_t y[2];
  int32_t x0;
  int32_t y0;

  value = LV_CLAMP(SCALE_MIN, value, SCALE_MAX);
  angle = SCALE_ROTATION +
          SCALE_ANGLE * (value - SCALE_MIN) / (SCALE_MAX - SCALE_MIN);
  cos = lv_trigo_cos(angle);
  sin = lv_trigo_sin(angle);

  x[0] = center + ((NEEDLE_START * cos) >> LV_TRIGO_SHIFT);
  y[0] = center + ((NEEDLE_START * sin) >> LV_TRIGO_SHIFT);
  x[1] = center + ((NEEDLE_LENGTH * cos) >> LV_TRIGO_SHIFT);
  y[1] = center + ((NEEDLE_LENGTH * sin) >> LV_TRIGO_SHIFT);

  x0 = LV_MIN(x[0], x[1]) - NEEDLE_WIDTH;
  y0 = LV_MIN(y[0], y[1]) - NEEDLE_WIDTH;
  points[0].x = x[0] - x0;
  points[0].y = y[0] - y0;
  points[1].x = x[1] - x0;
  points[1].y = y[1] - y0;

  lv_obj_set_pos(g_needle, x0, y0);
  lv_obj_set_size(g_needle, LV_ABS(x[1] - x[0]) + 2 * NEEDLE_WIDTH,
                  LV_ABS(y[1] - y[0]) + 2 * NEEDLE_WIDTH);
  lv_line_set_points(g_needle, points, 2);
}


static void boost_update(void)
{
  static float value;
  static int shown = -1;
  static uint32_t filtered;
  uint32_t steps;

  /* Apply the 10 ms filter once per elapsed period, redraws make this timer
   * run much slower than 10 ms.
   */

  steps = LV_MIN(lv_tick_elaps(filtered) / 10, 50);
  filtered += steps * 10;
  while (steps-- > 0)
    {
      value = value * 0.6f + g_boost * 0.4f;
    }

  set_needle(value);

  if ((int)value != shown)
    {
      shown = (int)value;
      lv_label_set_text_fmt(g_value, "%d", shown);
    }
}

/* No float printf, LIBC_FLOATINGPOINT is off */

static void format_value(char *buf, size_t size, float value, int decimals)
{
  int32_t scale = decimals == 2 ? 100 : decimals == 1 ? 10 : 1;
  int32_t x = value * scale + (value < 0 ? -0.5f : 0.5f);

  if (decimals == 0)
    {
      snprintf(buf, size, "%" PRId32, x);
    }
  else
    {
      snprintf(buf, size, "%s%" PRId32 ".%0*" PRId32, x < 0 ? "-" : "",
               LV_ABS(x) / scale, decimals, LV_ABS(x) % scale);
    }
}

/* Empty arc: at the start, or in the middle for a symmetrical one */

static int32_t arc_rest(lv_obj_t *arc)
{
  return lv_arc_get_mode(arc) == LV_ARC_MODE_SYMMETRICAL ? GAUGE_STEPS / 2 :
                                                           0;
}

static void gauge_update(struct gauge_s *gauge, float value)
{
  char text[12];
  lv_palette_t color;
  float scale = gauge->decimals == 2 ? 100 : gauge->decimals == 1 ? 10 : 1;

  /* Redraw only when the digits change, it delays the requests */

  value = roundf(value * scale) / scale;
  if (value == gauge->shown || (isnan(value) && isnan(gauge->shown)))
    {
      return;
    }

  gauge->shown = value;

  if (isnan(value))
    {
      lv_label_set_text(gauge->value, "--");
      lv_arc_set_value(gauge->arc, arc_rest(gauge->arc));
      return;
    }

  format_value(text, sizeof(text), value, gauge->decimals);
  lv_label_set_text(gauge->value, text);
  lv_arc_set_value(gauge->arc, (LV_CLAMP(gauge->min, value, gauge->max) -
                                gauge->min) * GAUGE_STEPS /
                               (gauge->max - gauge->min));

  color = value < gauge->low ? gauge->low_color :
          value > gauge->high ? gauge->high_color : gauge->color;
  lv_obj_set_style_arc_color(gauge->arc, lv_palette_main(color),
                             LV_PART_INDICATOR);
}

static void update_timer(lv_timer_t *timer)
{
  static int ready = -1;

  if (g_boost_page)
    {
      boost_update();
    }
  else
    {
      for (int i = 0; i < NMETRICS; i++)
        {
          gauge_update(&g_gauges[i], g_metric[i]);
        }
    }

  if (g_ready != ready)
    {
      ready = g_ready;
      lv_obj_set_style_text_color(g_bluetooth,
        lv_palette_main(ready ? LV_PALETTE_GREEN : LV_PALETTE_RED), 0);
    }

  /* Draw now instead of waiting for the display refresh timer */

  lv_refr_now(NULL);
}

#ifdef CONFIG_CAR_DEMO
static void demo_boost_cb(void *var, int32_t value)
{
  g_boost = value;
}

static void demo_metric_cb(void *var, int32_t value)
{
  *(volatile float *)var = value / 100.0f;
}

/* Sweep every scale and back, forever, each gauge at its own pace */

static void demo_start(void)
{
  lv_anim_t a;

  lv_anim_init(&a);
  lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);

  lv_anim_set_exec_cb(&a, demo_boost_cb);
  lv_anim_set_values(&a, SCALE_MIN, SCALE_MAX);
  lv_anim_set_duration(&a, 2000);
  lv_anim_set_playback_duration(&a, 2000);
  lv_anim_start(&a);

  lv_anim_set_exec_cb(&a, demo_metric_cb);
  for (int i = 0; i < NMETRICS; i++)
    {
      lv_anim_set_var(&a, (void *)&g_metric[i]);
      lv_anim_set_values(&a, g_gauges[i].min * 100,
                         g_gauges[i].max * 100);
      lv_anim_set_duration(&a, 2000 + 500 * i);
      lv_anim_set_playback_duration(&a, 2000 + 500 * i);
      lv_anim_start(&a);
    }
}
#endif

static void add_section(int32_t min, int32_t max, lv_style_t *style,
                        lv_palette_t color)
{
  lv_scale_section_t *section = lv_scale_add_section(g_scale);

  lv_style_init(style);
  lv_style_set_arc_color(style, lv_palette_main(color));
  lv_style_set_arc_width(style, 3);
  lv_style_set_line_color(style, lv_palette_main(color));

  lv_scale_section_set_range(section, min, max);
  lv_scale_section_set_style(section, LV_PART_MAIN, style);
  lv_scale_section_set_style(section, LV_PART_INDICATOR, style);
}

static void boost_create(void)
{
  static lv_style_t green;
  static lv_style_t red;
  lv_obj_t *scr = lv_screen_active();
  lv_obj_t *circle;
  lv_obj_t *unit;
  lv_draw_buf_t *face;
  lv_obj_t *box;

  /* Screen sized holder for the snapshot, the scale reports a large extra
   * draw size which would make a snapshot of the scale itself too big.
   */

  box = lv_obj_create(scr);
  lv_obj_remove_style_all(box);
  lv_obj_set_size(box, lv_display_get_horizontal_resolution(NULL),
                  lv_display_get_vertical_resolution(NULL));
  lv_obj_center(box);
  lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);

  g_scale = lv_scale_create(box);
  lv_obj_set_size(g_scale, SCREEN_SIZE, SCREEN_SIZE);
  lv_obj_center(g_scale);
  lv_scale_set_mode(g_scale, LV_SCALE_MODE_ROUND_INNER);
  lv_scale_set_range(g_scale, SCALE_MIN, SCALE_MAX);
  lv_scale_set_angle_range(g_scale, SCALE_ANGLE);
  lv_scale_set_rotation(g_scale, SCALE_ROTATION);
  lv_scale_set_total_tick_count(g_scale, 15);
  lv_scale_set_major_tick_every(g_scale, 1);
  lv_scale_set_label_show(g_scale, true);

  lv_obj_set_style_pad_all(g_scale, SCALE_PAD, LV_PART_MAIN);
  lv_obj_set_style_arc_width(g_scale, 0, LV_PART_MAIN);
  lv_obj_set_style_length(g_scale, 15, LV_PART_INDICATOR);
  lv_obj_set_style_line_width(g_scale, 3, LV_PART_INDICATOR);
  lv_obj_set_style_line_color(g_scale, lv_palette_main(LV_PALETTE_BLUE),
                              LV_PART_INDICATOR);
  lv_obj_set_style_text_color(g_scale, lv_palette_main(LV_PALETTE_BLUE),
                              LV_PART_INDICATOR);
  lv_obj_set_style_text_font(g_scale, &lv_font_montserrat_10,
                             LV_PART_INDICATOR);

  add_section(-60, 0, &green, LV_PALETTE_GREEN);
  add_section(105, 150, &red, LV_PALETTE_RED);

  /* Black center circle, the needle starts at its edge */

  circle = lv_obj_create(g_scale);
  lv_obj_set_size(circle, CENTER_SIZE, CENTER_SIZE);
  lv_obj_center(circle);
  lv_obj_set_style_radius(circle, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(circle, lv_color_black(), 0);
  lv_obj_set_style_border_color(circle, lv_color_black(), 0);
  lv_obj_set_style_border_width(circle, 1, 0);
  lv_obj_set_scrollbar_mode(circle, LV_SCROLLBAR_MODE_OFF);

  unit = lv_label_create(g_scale);
  lv_label_set_text(unit, "cbar");
  lv_obj_set_style_text_color(unit, lv_color_white(), 0);
  lv_obj_set_style_text_font(unit, &lv_font_montserrat_14, 0);
  lv_obj_align(unit, LV_ALIGN_CENTER, 0, 20);

  /* Nothing above changes, render it once so a frame only copies pixels
   * from it instead of drawing every tick, arc, label and the circle again.
   */

  lv_obj_update_layout(box);
  face = lv_snapshot_take(box, LV_COLOR_FORMAT_RGB565);
  if (face != NULL)
    {
      lv_obj_delete(box);
      g_scale = lv_image_create(scr);
      lv_image_set_src(g_scale, face);
      lv_obj_center(g_scale);
    }

  g_needle = lv_line_create(scr);
  lv_obj_set_style_line_width(g_needle, NEEDLE_WIDTH, 0);
  lv_obj_set_style_line_color(g_needle, lv_color_make(255, 0, 0), 0);
  set_needle(0);

  g_value = lv_label_create(scr);
  lv_label_set_text(g_value, "0");
  lv_obj_set_style_text_color(g_value, lv_color_white(), 0);
  lv_obj_set_style_text_font(g_value, &lv_font_montserrat_34, 0);
  lv_obj_center(g_value);
}

/* A 270 degrees arc open at the bottom, the value inside and the name in
 * the opening.
 */

static void gauge_create(struct gauge_s *gauge, int32_t x, int32_t y)
{
  lv_obj_t *name;

  gauge->arc = lv_arc_create(lv_screen_active());
  lv_obj_set_size(gauge->arc, GAUGE_SIZE, GAUGE_SIZE);
  lv_obj_align(gauge->arc, LV_ALIGN_CENTER, x, y);
  lv_obj_remove_style(gauge->arc, NULL, LV_PART_KNOB);
  lv_obj_remove_flag(gauge->arc, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(gauge->arc, LV_OBJ_FLAG_SCROLLABLE);
  lv_arc_set_bg_angles(gauge->arc, 135, 45);
  lv_arc_set_range(gauge->arc, 0, GAUGE_STEPS);
  lv_arc_set_value(gauge->arc, 0);

  lv_obj_set_style_pad_all(gauge->arc, 0, LV_PART_MAIN);
  lv_obj_set_style_arc_width(gauge->arc, GAUGE_WIDTH, LV_PART_MAIN);
  lv_obj_set_style_arc_width(gauge->arc, GAUGE_WIDTH, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(gauge->arc, lv_color_hex(0x303030),
                             LV_PART_MAIN);
  lv_obj_set_style_arc_color(gauge->arc, lv_palette_main(gauge->color),
                             LV_PART_INDICATOR);

  gauge->value = lv_label_create(gauge->arc);
  lv_label_set_text(gauge->value, "--");
  lv_obj_set_style_text_color(gauge->value, lv_color_white(), 0);
  lv_obj_set_style_text_font(gauge->value, &lv_font_montserrat_16, 0);
  lv_obj_center(gauge->value);
  gauge->shown = NAN;

  name = lv_label_create(gauge->arc);
  lv_label_set_text(name, gauge->name);
  lv_obj_set_style_text_color(name, lv_palette_main(LV_PALETTE_GREY), 0);
  lv_obj_set_style_text_font(name, gauge->name_font ? gauge->name_font :
                             &lv_font_montserrat_10, 0);
  lv_obj_align(name, LV_ALIGN_BOTTOM_MID, 0, 0);
}

/* An arc along the left or right edge of the screen, filling upwards, with
 * the value between it and the middle row.
 */

static void edge_create(struct gauge_s *gauge, bool left)
{
  int32_t size = lv_display_get_horizontal_resolution(NULL);
  int32_t x = left ? -EDGE_TEXT : EDGE_TEXT;
  lv_obj_t *scr = lv_screen_active();
  lv_obj_t *name;

  gauge->arc = lv_arc_create(scr);
  lv_obj_set_size(gauge->arc, size, size);
  lv_obj_center(gauge->arc);
  lv_obj_remove_style(gauge->arc, NULL, LV_PART_KNOB);
  lv_obj_remove_flag(gauge->arc, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(gauge->arc, LV_OBJ_FLAG_SCROLLABLE);
  lv_arc_set_bg_angles(gauge->arc,
                       left ? 180 - EDGE_ANGLE : 360 - EDGE_ANGLE,
                       left ? 180 + EDGE_ANGLE : EDGE_ANGLE);
  lv_arc_set_mode(gauge->arc, left ? LV_ARC_MODE_NORMAL :
                                     LV_ARC_MODE_REVERSE);
  lv_arc_set_range(gauge->arc, 0, GAUGE_STEPS);
  lv_arc_set_value(gauge->arc, 0);

  lv_obj_set_style_pad_all(gauge->arc, 0, LV_PART_MAIN);
  lv_obj_set_style_arc_width(gauge->arc, GAUGE_WIDTH, LV_PART_MAIN);
  lv_obj_set_style_arc_width(gauge->arc, GAUGE_WIDTH, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(gauge->arc, lv_color_hex(0x303030),
                             LV_PART_MAIN);
  lv_obj_set_style_arc_color(gauge->arc, lv_palette_main(gauge->color),
                             LV_PART_INDICATOR);

  gauge->value = lv_label_create(scr);
  lv_label_set_text(gauge->value, "--");
  lv_obj_set_style_text_color(gauge->value, lv_color_white(), 0);
  lv_obj_set_style_text_font(gauge->value, &lv_font_montserrat_16, 0);
  lv_obj_align(gauge->value, LV_ALIGN_CENTER, x, 0);
  gauge->shown = NAN;

  if (gauge->name_image != NULL)
    {
      name = lv_image_create(scr);
      lv_image_set_src(name, gauge->name_image);
    }
  else
    {
      name = lv_label_create(scr);
      lv_label_set_text(name, gauge->name);
      lv_obj_set_style_text_color(name, lv_palette_main(LV_PALETTE_GREY),
                                  0);
      lv_obj_set_style_text_font(name, &lv_font_montserrat_10, 0);
    }

  lv_obj_align(name, LV_ALIGN_CENTER, x, -16);
}

/* Small label inside the lambda arc, clear of the corner gauges */

static void lambda_end(const char *text, int32_t y, lv_palette_t color)
{
  lv_obj_t *label = lv_label_create(lv_screen_active());

  lv_label_set_text(label, text);
  lv_obj_set_style_text_color(label, lv_palette_main(color), 0);
  lv_obj_set_style_text_font(label, &lv_font_montserrat_8, 0);
  lv_obj_align(label, LV_ALIGN_CENTER, -LAMBDA_END_X, y);
}

static void engine_create(void)
{
  uint32_t grey = lv_color_to_u32(lv_palette_main(LV_PALETTE_GREY));

  for (int i = 0; i < LAMBDA_W * LAMBDA_H; i++)
    {
      g_lambda_argb[i] = (grey & 0xffffff) |
                         ((uint32_t)g_lambda_alpha[i] << 24);
    }

  /* First, the grid gauges are drawn over the screen sized side arcs */

  edge_create(&g_gauges[M_LAMBDA], true);
  edge_create(&g_gauges[M_BATTERY], false);

  /* Lambda fills from 1.0 in the middle, down when rich and up when lean */

  lv_arc_set_mode(g_gauges[M_LAMBDA].arc, LV_ARC_MODE_SYMMETRICAL);
  lv_arc_set_value(g_gauges[M_LAMBDA].arc, GAUGE_STEPS / 2);
  lambda_end("AIR", -LAMBDA_END_Y, LV_PALETTE_BLUE);
  lambda_end("FUEL", LAMBDA_END_Y, LV_PALETTE_AMBER);

  for (int i = 0; i < M_LAMBDA; i++)
    {
      gauge_create(&g_gauges[i], (i % 2 ? 1 : -1) * GAUGE_COLUMN,
                   (i / 2 - 1) * GAUGE_ROW);
    }
}

static lv_obj_t *screen_create(void (*create)(void))
{
  lv_obj_t *scr = lv_obj_create(NULL);

  lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
  lv_obj_set_scrollbar_mode(scr, LV_SCROLLBAR_MODE_OFF);

  /* The pages are drawn on the active screen */

  lv_screen_load(scr);
  create();
  return scr;
}

/* Boost: at 45 degrees, a third of the gauge size from the center.
 * Engine: bottom center, between the open ends of the last row.
 */

static void page_show(bool boost)
{
  g_boost_page = boost;
  lv_screen_load(boost ? g_boost_screen : g_engine_screen);
  lv_obj_align(g_bluetooth, LV_ALIGN_CENTER, boost ? 64 : 0,
               boost ? 64 : 106);
}

/* Both pages are kept, a press only loads the other screen */

static void ui_create(void)
{
  lv_obj_t *initial = lv_screen_active();

  g_engine_screen = screen_create(engine_create);
  g_boost_screen = screen_create(boost_create);
  lv_obj_delete(initial);

  /* Over both pages */

  g_bluetooth = lv_label_create(lv_layer_top());
  lv_label_set_text(g_bluetooth, LV_SYMBOL_BLUETOOTH);
  lv_obj_set_style_text_color(g_bluetooth,
                              lv_palette_main(LV_PALETTE_GREY), 0);
  lv_obj_set_style_text_font(g_bluetooth, &lv_font_montserrat_16, 0);

  page_show(true);
  lv_timer_create(update_timer, FRAME_PERIOD_MS, NULL);

#ifdef CONFIG_CAR_DEMO
  demo_start();
#endif
}

/* The BOOT button toggles the page, once its state is stable */

static void button_poll(void)
{
  static btn_buttonset_t raw;
  static btn_buttonset_t stable;
  static uint32_t changed;
  btn_buttonset_t buttons;

  if (g_button < 0 ||
      read(g_button, &buttons, sizeof(buttons)) != sizeof(buttons))
    {
      return;
    }

  if (buttons != raw)
    {
      raw = buttons;
      changed = lv_tick_get();
    }
  else if (raw != stable && lv_tick_elaps(changed) >= BUTTON_DEBOUNCE_MS)
    {
      stable = raw;
      if (stable & 1)
        {
          page_show(!g_boost_page);
        }
    }
}

int main(int argc, char *argv[])
{
  static struct ble_npl_task hci;
  static struct ble_npl_task host;
  lv_nuttx_dsc_t info;
  lv_nuttx_result_t result;

  /* Drop the log when nobody reads the USB console, instead of blocking
   * the gauge until the buffer drains.
   */

  fcntl(STDOUT_FILENO, F_SETFL,
        fcntl(STDOUT_FILENO, F_GETFL) | O_NONBLOCK);

  /* NimBLE talks to the controller through the bnep0 HCI socket */

  netlib_ifup("bnep0");
  nimble_port_init();
  ble_hs_cfg.sync_cb = on_sync;

  ble_npl_task_init(&hci, "hci_sock", hci_task, NULL, 100,
                    BLE_NPL_TIME_FOREVER, NULL, 0);
  ble_npl_task_init(&host, "ble_host", host_task, NULL, 100,
                    BLE_NPL_TIME_FOREVER, NULL, 0);

  lv_init();
  lv_nuttx_dsc_init(&info);
  info.fb_path = "/dev/lcd0";
  lv_nuttx_init(&info, &result);
  if (result.disp == NULL)
    {
      printf("Failed to open /dev/lcd0\n");
      return 1;
    }

  ui_create();
  g_button = open("/dev/buttons", O_RDONLY | O_NONBLOCK);

  while (true)
    {
      uint32_t idle;

      button_poll();
      obd_poll();
      idle = lv_timer_handler();
      /* Sleep until the next LVGL timer, at least 1 ms to let BLE run */

      usleep(LV_CLAMP(1, idle, FRAME_PERIOD_MS) * 1000);
    }

  return 0;
}
