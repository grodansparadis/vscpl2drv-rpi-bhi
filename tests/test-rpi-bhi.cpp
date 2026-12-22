// test-rpi-bhi.cpp
//
// Loads the driver through the VSCP Level II driver API (VSCPOpen, VSCPRead,
// VSCPClose) with simulated BHI260AP and BHI360 chips, which take Bosch's
// firmware files through Bosch's Sensor APIs, and checks the measurement
// events: the sixteen measurements and their values, types, units and
// sensor indexes, the virtual sensors of the firmware, the chips, the
// firmware settings, the orientation and the declination, the linear
// acceleration, the ranges, the classes and codings, the temperature
// correction, the measurement settings (enable, index, guid-id), the
// angular rate unit, the interval, autodetection and the error events.

#include <dlfcn.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <chrono>
#include <string>
#include <vector>

#include <vscp.h>
#include <vscp-class.h>
#include <vscp-type.h>

// ---- The chip ----

// A Bosch IMU that is not one of the driver's chips
#define OTHER_CHIP "bmi160"
// The I2C address the simulated sensor does not answer at
#define OTHER_ADDRESS "0x29"
// The simulated Earth's field (µT): north and down
#define FIELD_NORTH 20.0
#define FIELD_DOWN  40.0

// The driver API
typedef long (*fnOpen)(const char *, const char *);
typedef int (*fnClose)(long);
typedef int (*fnRead)(long, vscpEvent *, unsigned long);
typedef unsigned long (*fnGetVersion)(void);

static fnOpen pOpen;
static fnClose pClose;
static fnRead pRead;
static fnGetVersion pGetVersion;

static int g_failed = 0;
static int g_passed = 0;

// The driver's GUID
static const uint8_t g_guid[16] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC,
                                    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00, 0x02 };

struct event_t {
  uint16_t vscp_class;
  uint16_t vscp_type;
  std::vector<uint8_t> data;
  uint8_t guid[16];
};

static void
check(bool ok, const std::string &what)
{
  if (ok) {
    g_passed++;
    printf("PASS: %s\n", what.c_str());
  }
  else {
    g_failed++;
    printf("FAIL: %s\n", what.c_str());
  }
}

// The firmware folder of the tests: bhi260ap/ and bhi360/ are links to the
// folders of Bosch's firmware in the build
static std::string g_folder;

// The driver configuration: no autodetection on the real I2C buses, a
// short interval, the tests' firmware folder, no logging
static std::string
config(const std::string &extra)
{
  return std::string("{ \"interval\" : 1, \"autodetect\" : false, \"firmware-folder\" : \"") + g_folder + "\", " +
         extra + ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }";
}

// Read one event from the driver. Returns false on timeout.
static bool
receive(long h, event_t &e, unsigned long timeout = 3000)
{
  vscpEvent ev;
  memset(&ev, 0, sizeof(ev));
  if (0 != pRead(h, &ev, timeout)) {
    return false;
  }
  e.vscp_class = ev.vscp_class;
  e.vscp_type  = ev.vscp_type;
  e.data.assign(ev.pdata, ev.pdata + ev.sizeData);
  memcpy(e.guid, ev.GUID, 16);
  delete[] ev.pdata;
  return true;
}

// Big endian (MSB first) float and double
static double
getFloat(const uint8_t *p)
{
  uint32_t u = ((uint32_t) p[0] << 24) | ((uint32_t) p[1] << 16) | ((uint32_t) p[2] << 8) | p[3];
  float f;
  memcpy(&f, &u, 4);
  return f;
}

static double
getDouble(const uint8_t *p)
{
  uint64_t u = 0;
  for (int i = 0; i < 8; i++) {
    u = (u << 8) | p[i];
  }
  double d;
  memcpy(&d, &u, 8);
  return d;
}

static bool
near(double a, double b, double rel = 0.005)
{
  return fabs(a - b) <= rel * fabs(b) + 1e-9;
}

// All events of one reading: they come together, the next reading a
// second later
static std::vector<event_t>
reading(long h)
{
  std::vector<event_t> v;
  event_t e;
  if (!receive(h, e)) {
    return v;
  }
  v.push_back(e);
  while (receive(h, e, 300)) {
    v.push_back(e);
  }
  // TEST_DUMP=1 prints the events, to see why a check fails
  if (NULL != getenv("TEST_DUMP")) {
    for (const event_t &d : v) {
      printf("      class %u type %u data", d.vscp_class, d.vscp_type);
      for (uint8_t b : d.data) {
        printf(" %02X", b);
      }
      if ((VSCP_CLASS1_MEASUREMENT == d.vscp_class) && (5 == d.data.size()) && (0xA0 == (d.data[0] & 0xE0))) {
        printf(" = %g", getFloat(&d.data[1]));
      }
      printf("\n");
    }
  }
  return v;
}

// Open the driver, take the events of its first reading, close it
static std::vector<event_t>
firstReading(const std::string &cfg)
{
  std::vector<event_t> v;
  long h = pOpen(config(cfg).c_str(), (const char *) g_guid);
  if (0 == h) {
    return v;
  }
  v = reading(h);
  pClose(h);
  return v;
}

// The event of a type and CLASS1.MEASUREMENT sensor index (or Level II index)
static const event_t *
find(const std::vector<event_t> &v, uint16_t type, int index)
{
  for (const event_t &e : v) {
    if (e.vscp_type != type) {
      continue;
    }
    int idx = -1;
    if (VSCP_CLASS1_MEASUREMENT == e.vscp_class) {
      idx = e.data[0] & 7;
    }
    else if ((VSCP_CLASS2_MEASUREMENT_FLOAT == e.vscp_class) || (VSCP_CLASS2_MEASUREMENT_STR == e.vscp_class) ||
             (VSCP_CLASS1_MEASUREZONE == e.vscp_class)) {
      idx = e.data[0];
    }
    if ((index < 0) || (idx == index)) {
      return &e;
    }
  }
  return NULL;
}

// CLASS1.MEASUREMENT float: unit and value
static bool
isFloat(const event_t *pe, int unit, double value, double rel = 0.001)
{
  return (NULL != pe) && (VSCP_CLASS1_MEASUREMENT == pe->vscp_class) && (5 == pe->data.size()) &&
         (0xA0 == (pe->data[0] & 0xE0)) && (unit == ((pe->data[0] >> 3) & 3)) &&
         near(getFloat(&pe->data[1]), value, rel);
}

// A normalized integer (data coding byte, exponent byte, signed integer MSB
// first) of len bytes
static double
getNormalized(const uint8_t *p, size_t len)
{
  if (len < 3) {
    return NAN;
  }
  int64_t n = static_cast<int8_t>(p[2]);
  for (size_t i = 3; i < len; i++) {
    n = n * 256 + p[i];
  }
  double v = static_cast<double>(n);
  double f = pow(10.0, p[1] & 0x1F);
  return (p[1] & 0x80) ? v / f : v * f;
}

// The pitch and roll (degrees) of the gravity, as the IMU drivers: pitch
// -90-90°, roll -180-180°
static const double G = 9.80665;

static void
angles(double x, double y, double z, double &pitch, double &roll)
{
  pitch = atan2(-x, sqrt(y * y + z * z)) * 180 / M_PI;
  roll  = atan2(y, z) * 180 / M_PI;
}

// The simulated sensor's magnetic field (µT) in the chip's axes, for an
// acceleration (g) and a heading (°): the Earth's field (FIELD_NORTH towards
// north, FIELD_DOWN down) with north at the heading from the x axis
static void
field(double ax, double ay, double az, double heading, double m[3])
{
  double g    = sqrt(ax * ax + ay * ay + az * az);
  double d[3] = { -ax / g, -ay / g, -az / g };
  double f[3] = { 1 - d[0] * d[0], -d[0] * d[1], -d[0] * d[2] };
  double n    = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
  if (n < 1e-6) {
    f[0] = -d[1] * d[0];
    f[1] = 1 - d[1] * d[1];
    f[2] = -d[1] * d[2];
    n    = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
  }
  for (int i = 0; i < 3; i++) {
    f[i] /= n;
  }
  double r[3] = { d[1] * f[2] - d[2] * f[1], d[2] * f[0] - d[0] * f[2], d[0] * f[1] - d[1] * f[0] };
  double h    = heading * M_PI / 180;
  for (int i = 0; i < 3; i++) {
    m[i] = FIELD_NORTH * (cos(h) * f[i] - sin(h) * r[i]) + FIELD_DOWN * d[i];
  }
}

// The value of a CLASS1.MEASUREMENT float event (NAN if there is none)
static double
value(const event_t *pe)
{
  return ((NULL != pe) && (5 == pe->data.size())) ? getFloat(&pe->data[1]) : NAN;
}

// A sensor: "ax,ay,az,gx,gy,gz[,name=value...]" (g, °/s)
static std::string
sensor(const std::string &sim, const std::string &extra = "")
{
  return "\"sensors\" : [ { \"device\" : \"simulate:" + sim + "\"" + (extra.empty() ? "" : ", " + extra) + " } ]";
}

// A rate in °/s in rpm
static double
rpm(double dps)
{
  return dps / 6.0;
}

// A flux density in µT, or one of its parts, matches (in tesla); the
// resolution is 2500 µT / 32768
static bool
isFlux(const event_t *pe, double uT)
{
  return (NULL != pe) && (VSCP_CLASS1_MEASUREMENT == pe->vscp_class) && (5 == pe->data.size()) &&
         (0 == ((pe->data[0] >> 3) & 3)) && (fabs(getFloat(&pe->data[1]) * 1e6 - uT) <= 0.04);
}

// An angle (degree) matches
static bool
isAngle(const event_t *pe, double deg)
{
  return (NULL != pe) && (VSCP_CLASS1_MEASUREMENT == pe->vscp_class) && (5 == pe->data.size()) &&
         (1 == ((pe->data[0] >> 3) & 3)) && (fabs(getFloat(&pe->data[1]) - deg) <= 0.02);
}

// Acceleration x, y, z (in g) at indexes 0-2, the angular rate (°/s) at
// 0-2 in rpm, the pitch and roll at 3 and 4 (°)
static bool
isImu(const std::vector<event_t> &v, double x, double y, double z, double gx, double gy, double gz)
{
  double pitch, roll;
  angles(x, y, z, pitch, roll);
  return isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, x * G, 0.002) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1), 0, y * G, 0.002) &&
         isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2), 0, z * G, 0.002) &&
         (fabs(value(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0)) - rpm(gx)) <= 0.011) &&
         (fabs(value(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1)) - rpm(gy)) <= 0.011) &&
         (fabs(value(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2)) - rpm(gz)) <= 0.011) &&
         isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), pitch) &&
         isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), roll);
}

// ... and the magnetic flux density at 0-2 (T) and the heading at 5 (°)
static bool
isReading(const std::vector<event_t> &v, double x, double y, double z, double gx, double gy, double gz, double heading)
{
  double m[3];
  field(x, y, z, heading, m);
  return isImu(v, x, y, z, gx, gy, gz) && isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 0), m[0]) &&
         isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 1), m[1]) &&
         isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 2), m[2]) &&
         isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), heading);
}

// The temperature at index 6 in °C (steps of 0.01 °C)
static bool
isTemperature(const std::vector<event_t> &v, double t)
{
  double r = value(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6));
  return fabs(r - t) <= 0.006;
}

// Open the driver and check that a sensor gives CLASS1.ERROR (hardware
// error) with its index, and no reading
static bool
errorReading(const std::string &cfg, int index)
{
  long h = pOpen(config(cfg).c_str(), (const char *) g_guid);
  if (0 == h) {
    return false;
  }
  event_t e;
  bool ok = receive(h, e, 5000) && (VSCP_CLASS1_ERROR == e.vscp_class) && (VSCP_TYPE_ERROR_HARDWARE == e.vscp_type) &&
            (3 == e.data.size()) && (index == e.data[0]);
  pClose(h);
  return ok;
}

int
main(int argc, char *argv[])
{
  // Unbuffered: if the test is stopped, what it printed is not lost
  setvbuf(stdout, NULL, _IONBF, 0);

  if (argc < 4) {
    fprintf(stderr, "Usage: %s <path to the driver> <BHI260AP firmware folder> <BHI360 firmware folder>\n", argv[0]);
    return 2;
  }

  // The firmware folder: links to Bosch's firmware folders. The links need
  // their full paths.
  char fw260[PATH_MAX], fw360[PATH_MAX];
  if ((NULL == realpath(argv[2], fw260)) || (NULL == realpath(argv[3], fw360))) {
    fprintf(stderr, "The firmware folders %s and %s are not there\n", argv[2], argv[3]);
    return 2;
  }
  argv[2]     = fw260;
  argv[3]     = fw360;
  char tmpl[] = "/tmp/test-rpi-bhi-XXXXXX";
  if (NULL == mkdtemp(tmpl)) {
    fprintf(stderr, "Failed to make a temporary folder\n");
    return 2;
  }
  g_folder            = tmpl;
  std::string link260 = g_folder + "/bhi260ap";
  std::string link360 = g_folder + "/bhi360";
  if ((0 != symlink(argv[2], link260.c_str())) || (0 != symlink(argv[3], link360.c_str()))) {
    fprintf(stderr, "Failed to link the firmware folders\n");
    return 2;
  }

  void *lib = dlopen(argv[1], RTLD_NOW);
  if (NULL == lib) {
    fprintf(stderr, "Failed to load %s: %s\n", argv[1], dlerror());
    return 2;
  }

  pOpen       = (fnOpen) dlsym(lib, "VSCPOpen");
  pClose      = (fnClose) dlsym(lib, "VSCPClose");
  pRead       = (fnRead) dlsym(lib, "VSCPRead");
  pGetVersion = (fnGetVersion) dlsym(lib, "VSCPGetVersion");
  if (!pOpen || !pClose || !pRead || !pGetVersion) {
    fprintf(stderr, "The driver does not have the Level II driver API\n");
    return 2;
  }
  printf("Driver version 0x%08lX\n", pGetVersion());

  std::vector<event_t> v;
  const event_t *pe;
  // A BHI260AP with all the virtual sensors the driver reads: the
  // auxiliary magnetometer, temperature, pressure, humidity and gas sensors
  const std::string all = "0.5,-0.25,0.75,90,-45,12.5,temperature=31,heading=120,pressure=101325,humidity=45,"
                          "gas=150000";
  const std::string sim = sensor(all);
  double pitch, roll, m[3];
  angles(0.5, -0.25, 0.75, pitch, roll);
  field(0.5, -0.25, 0.75, 120, m);

  // ---- The sixteen measurements, CLASS1.MEASUREMENT float ----

  v = firstReading(sim);
  check(16 == v.size(), "Sixteen measurement events in a reading");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 0.5 * G, 0.002),
        "Acceleration x, index 0, m/s²: " + std::to_string(0.5 * G));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1), 0, -0.25 * G, 0.002),
        "Acceleration y, index 1, m/s²: " + std::to_string(-0.25 * G));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2), 0, 0.75 * G, 0.002),
        "Acceleration z, index 2, m/s²: " + std::to_string(0.75 * G));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, 15, 0.002),
        "Angular rate x, frequency index 0, rpm: 90 °/s is 15 rpm");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 3, -7.5, 0.002),
        "Angular rate y, frequency index 1, rpm: -45 °/s is -7.5 rpm");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2), 3, rpm(12.5), 0.005),
        "Angular rate z, frequency index 2, rpm: 12.5 °/s is " + std::to_string(rpm(12.5)) + " rpm");
  check(isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 0), m[0]),
        "Flux density x, index 0, tesla: " + std::to_string(m[0]) + " µT");
  check(isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 1), m[1]),
        "Flux density y, index 1: " + std::to_string(m[1]) + " µT");
  check(isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 2), m[2]),
        "Flux density z, index 2: " + std::to_string(m[2]) + " µT");
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), pitch), "Pitch, index 3, degree: " + std::to_string(pitch));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), roll), "Roll, index 4, degree: " + std::to_string(roll));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 120), "Heading, index 5, degree: 120");
  check(isTemperature(v, 31) && (1 == ((find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6)->data[0] >> 3) & 3)),
        "Temperature, index 6, °C: 31");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 7), 0, 101325, 0.00001), "Pressure, index 7, Pa: 101325");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_HUMIDITY, 7), 0, 45, 0.00001), "Humidity, index 7, %RH: 45");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, 7), 0, 150000, 0.00001),
        "Gas resistance, index 7, Ω: 150000");
  check((16 == v.size()) && (0 == memcmp(v[0].guid, g_guid, 16)), "The events have the driver's GUID");

  // ---- The firmware's virtual sensors ----

  v = firstReading(sensor("0.5,-0.25,0.75,90,-45,12.5"));
  check((8 == v.size()) && isImu(v, 0.5, -0.25, 0.75, 90, -45, 12.5) &&
          !find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, -1) && !find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5) &&
          !find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, -1),
        "Firmware for the chip alone: acceleration, angular rate, pitch and roll (eight events)");

  v = firstReading(sensor("0.5,-0.25,0.75,90,-45,12.5,nogravity"));
  check((8 == v.size()) && isImu(v, 0.5, -0.25, 0.75, 90, -45, 12.5),
        "Firmware with no gravity sensor: the pitch and roll of the acceleration");

  v = firstReading(sensor("0,0,1,0,0,0,heading=200"));
  check((12 == v.size()) && isReading(v, 0, 0, 1, 0, 0, 0, 200),
        "Firmware with a magnetometer: magnetic field and heading 200°");

  v = firstReading(sensor("0,0,1,0,0,0,pressure=95000.5,temperature=-12.34"));
  check((10 == v.size()) && isTemperature(v, -12.34) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 7), 0, 95000.5, 0.000001),
        "Firmware with a barometer: -12.34 °C, 95000.5 Pa");

  // ---- The chips ----

  v = firstReading(sensor(all, "\"chip\" : \"bhi260ap\""));
  check((16 == v.size()) && isReading(v, 0.5, -0.25, 0.75, 90, -45, 12.5, 120),
        "\"chip\" : \"bhi260ap\": the same reading");

  v = firstReading(sensor(all + ",bhi360", "\"chip\" : \"bhi360\""));
  check((16 == v.size()) && isReading(v, 0.5, -0.25, 0.75, 90, -45, 12.5, 120) && isTemperature(v, 31),
        "\"chip\" : \"bhi360\": a BHI360 (its own API and firmware), the same reading");

  v = firstReading(sensor("-0.3,0.4,-0.85,-1500,700,-250,heading=300,bhi360", "\"chip\" : \"auto\""));
  check((12 == v.size()) && isReading(v, -0.3, 0.4, -0.85, -1500, 700, -250, 300),
        "\"chip\" : \"auto\" finds a BHI360: -0.3, 0.4, -0.85 g, -1500, 700, -250 °/s, heading 300°");

  check(errorReading(sensor(all, "\"chip\" : \"bhi360\", \"index\" : 2"), 2),
        "\"chip\" : \"bhi360\" on a BHI260AP: CLASS1.ERROR");

  check(0 == pOpen(config(sensor(all, "\"chip\" : \"" OTHER_CHIP "\"")).c_str(), (const char *) g_guid),
        "\"chip\" : \"" OTHER_CHIP "\" (not one of the driver's chips): VSCPOpen fails");

  // ---- Firmware ----

  v = firstReading(sensor(all, "\"firmware\" : \"BHI260AP_aux_BMM150_BMP390_BME688.fw\""));
  check(16 == v.size(), "\"firmware\" : a file of the firmware folder");

  v = firstReading(sensor(all, std::string("\"firmware\" : \"") + argv[2] + "/BHI260AP_BMP390.fw\""));
  check(16 == v.size(), "\"firmware\" : a path");

  check(errorReading(sensor(all, "\"firmware\" : \"does-not-exist.fw\", \"index\" : 3"), 3),
        "A firmware file that is not there: CLASS1.ERROR");

  check(errorReading(sensor(all, std::string("\"firmware\" : \"") + argv[2] + "/../../LICENSE\", \"index\" : 4"), 4),
        "A file that is not firmware (Bosch's API refuses it): CLASS1.ERROR");

  check(errorReading(sensor(all, "\"firmware-folder\" : \"/does-not-exist\", \"index\" : 5"), 5),
        "A firmware folder that is not there: CLASS1.ERROR");

  // ---- Orientation ----

  v  = firstReading(sensor("0,0,1,0,0,0,heading=0"));
  pe = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3);
  check((12 == v.size()) && (0 == value(pe)) && !std::signbit(value(pe)) &&
          (0 == value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4))) &&
          !std::signbit(value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4))) &&
          (0 == value(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5))) &&
          (0 == value(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0))),
        "Flat, still, facing north: pitch, roll, heading and angular rate 0 (not -0)");
  check(isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 0), FIELD_NORTH) &&
          isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 1), 0) &&
          isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 2), -FIELD_DOWN),
        "... the field: 20 µT along x (north), -40 µT along z (down)");

  v = firstReading(sensor("0,0,1,0,0,0,heading=90"));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 90) &&
          isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 0), 0) &&
          isFlux(find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 1), FIELD_NORTH),
        "Facing east: heading 90°, north along y");

  v = firstReading(sensor("0,1,0,0,0,0"));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), 90) && isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), 0),
        "y up: roll 90°, pitch 0°");

  v = firstReading(sensor("1,0,0,0,0,0"));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), -90), "x up: pitch -90°");

  v = firstReading(sensor("0,0,-1,0,0,0"));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), 180), "Upside down: roll 180°");

  v = firstReading(sensor("0,0,1,0,0,0,heading=350") + ", \"declination\" : 15");
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 5), "Declination 15°: heading 350° is 5°");

  v = firstReading(sensor("0,0,1,0,0,0,heading=10", "\"declination\" : -20"));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 350), "Declination -20° for the sensor: heading 10° is 350°");

  v = firstReading(sensor("0,0,1,0,0,0,heading=10") + ", \"declination\" : 200");
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 10), "Declination 200 is refused: 0 is used");

  v = firstReading(sensor("0,0,1,0,0,0,heading=359.9"));
  check(isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 359.9),
        "Heading 359.9°: 359.9° (the samples are averaged as directions)");

  v = firstReading(sim + ", \"angle-unit\" : \"radian\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), 0, pitch * M_PI / 180, 0.002) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5), 0, 120 * M_PI / 180, 0.0002),
        "Angle unit radian: unit 0, heading " + std::to_string(120 * M_PI / 180) + " rad");

  // ---- Acceleration ----

  v = firstReading(sim + ", \"acceleration\" : \"linear\"");
  check((16 == v.size()) && (0 == value(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0))) &&
          (0 == value(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2))) &&
          isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 3), pitch),
        "Linear acceleration: 0 for a still chip (the gravity is removed); the angles of the gravity");

  v = firstReading(sensor("0.5,-0.25,0.75,0,0,0,nogravity") + ", \"acceleration\" : \"linear\"");
  check((8 == v.size()) && (0 == value(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1))) &&
          isAngle(find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4), roll),
        "Linear acceleration with no gravity sensor: the angles of the total acceleration");

  v = firstReading(sim + ", \"acceleration\" : \"gravity\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 2), 0, 0.75 * G, 0.002),
        "Acceleration \"gravity\" is refused: the total acceleration");

  v = firstReading(sensor("6,0,1,0,0,0"));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 6 * G, 0.001),
        "The firmware's range (8 g): 6 g reads as 6 g");

  v = firstReading(sensor("6,0,1,0,0,0") + ", \"accelerometer-range\" : 4");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 4 * G, 0.001),
        "Accelerometer range 4 g: 6 g reads as 4 g");

  v = firstReading(sensor("0.5,0,1,0,0,0", "\"accelerometer-range\" : 2"));
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 0.5 * G, 0.001),
        "Accelerometer range 2 g for the sensor: 0.5 g");

  v = firstReading(sensor("6,0,1,0,0,0") + ", \"accelerometer-range\" : 3");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0), 0, 6 * G, 0.001),
        "Accelerometer range 3 is refused: the firmware's");

  // ---- Angular rate ----

  v = firstReading(sim + ", \"angular-rate-unit\" : \"Hz\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 0, 0.25, 0.002) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 0, -0.125, 0.002),
        "Angular rate unit Hz: unit 0, 90 °/s is 0.25 revolutions per second");

  v = firstReading(sim + ", \"angular-rate-unit\" : \"deg/s\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, 15, 0.002),
        "Angular rate unit deg/s is refused: rpm is used");

  v = firstReading(sensor("0,0,1,400,-100,0") + ", \"gyroscope-range\" : 250");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, rpm(250), 0.001) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 1), 3, rpm(-100), 0.001),
        "Gyroscope range 250 °/s: 400 °/s reads as 250 °/s, -100 °/s as -100 °/s");

  v = firstReading(sensor("0,0,1,400,0,0") + ", \"gyroscope-range\" : 300");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 0), 3, rpm(400), 0.001),
        "Gyroscope range 300 is refused: the firmware's");

  // ---- Measurement settings ----

  v = firstReading(sim + ", \"rate\" : 100");
  check((16 == v.size()) && isReading(v, 0.5, -0.25, 0.75, 90, -45, 12.5, 120), "Rate 100 Hz: the same reading");

  v = firstReading(sim + ", \"rate\" : 0");
  check(16 == v.size(), "Rate 0 is refused: 25 Hz is used");

  v = firstReading(sim + ", \"temperature-correction\" : 2.5");
  check(isTemperature(v, 28.5), "Temperature correction 2.5: 28.5");

  v = firstReading(sensor("0,0,1,0,0,0,temperature=21.37"));
  check(isTemperature(v, 21.37), "Temperature 21.37 °C: the hundredths are kept");

  v  = firstReading(sim + ", \"measurements\" : { \"temperature\" : { \"index\" : 5, \"guid-id\" : 258 }, "
                          "\"heading\" : false, \"roll\" : { \"enable\" : false }, \"angular-rate-z\" : false, "
                          "\"flux-density-x\" : false, \"gas\" : false, \"angular-rate-y\" : { \"index\" : 5 } }");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 5);
  check((11 == v.size()) && (NULL != pe) && (1 == pe->guid[14]) && (2 == pe->guid[15]) &&
          (0 == memcmp(pe->guid, g_guid, 14)) && !find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4) &&
          !find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5) && !find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 2) &&
          !find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 0) &&
          !find(v, VSCP_TYPE_MEASUREMENT_ELECTRICAL_RESISTANCE, -1) &&
          isFloat(find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 5), 3, -7.5, 0.002),
        "Measurements: temperature index 5 with GUID id 0x0102; heading, roll, angular rate z, flux density x and "
        "gas off; angular rate y at index 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 0);
  check((NULL != pe) && (0 == memcmp(pe->guid, g_guid, 16)), "... the others keep the driver's GUID");

  v = firstReading(sim + ", \"measurements\" : { \"tilt\" : false }");
  check(16 == v.size(), "Measurement \"tilt\" is refused: all are sent");

  v  = firstReading(sensor(all, "\"index\" : 8, \"zone\" : 4, \"subzone\" : 5") + ", \"vscp-class\" : 1060");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 10);
  check((16 == v.size()) && (NULL != pe) && (12 == pe->data.size()) && (4 == pe->data[1]) && (5 == pe->data[2]) &&
          (0 == pe->data[3]) && near(getDouble(&pe->data[4]), 0.75 * G, 0.002),
        "Sensor index 8, zone 4, subzone 5: acceleration z at index 10");
  pe = find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 15);
  check((NULL != pe) && (0 == pe->data[3]) && near(getDouble(&pe->data[4]), 101325, 0.00001),
        "... pressure at index 15, Pa");

  // ---- Units, classes and codings ----

  v = firstReading(sim + ", \"temperature-unit\" : \"K\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6), 0, 304.15, 0.0001),
        "Temperature unit K: 304.15 K, unit 0");

  v = firstReading(sim + ", \"temperature-unit\" : \"F\"");
  check(isFloat(find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6), 2, 87.8, 0.0001), "Temperature unit F: 87.8 °F, unit 2");

  v  = firstReading(sim + ", \"vscp-class\" : 1060, \"zone\" : 4, \"subzone\" : 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 5);
  check((16 == v.size()) && (NULL != pe) && (VSCP_CLASS2_MEASUREMENT_FLOAT == pe->vscp_class) &&
          (12 == pe->data.size()) && (4 == pe->data[1]) && (5 == pe->data[2]) && (1 == pe->data[3]) &&
          near(getDouble(&pe->data[4]), 120, 0.0001),
        "CLASS2.MEASUREMENT_FLOAT: heading index 5, zone 4, subzone 5, degree");

  v  = firstReading(sim + ", \"vscp-class\" : 1040");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1);
  check((NULL != pe) && (VSCP_CLASS2_MEASUREMENT_STR == pe->vscp_class) && (0 == pe->data[3]) &&
          near(atof(std::string(pe->data.begin() + 4, pe->data.end()).c_str()), -0.25 * G, 0.002),
        "CLASS2.MEASUREMENT_STR: acceleration y");

  v  = firstReading(sim + ", \"vscp-class\" : 65, \"zone\" : 4, \"subzone\" : 5");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 4);
  check((16 == v.size()) && (NULL != pe) && (VSCP_CLASS1_MEASUREZONE == pe->vscp_class) && (4 == pe->data[1]) &&
          (5 == pe->data[2]) && (pe->data.size() >= 6) && (pe->data.size() <= 8) && (0x88 == pe->data[3]) &&
          near(getNormalized(&pe->data[3], pe->data.size() - 3), roll, 0.002),
        "CLASS1.MEASUREZONE: roll index 4, zone 4, subzone 5, degree, " +
          (pe ? std::to_string(getNormalized(&pe->data[3], pe->data.size() - 3)) : std::string("-")));

  v = firstReading(sim + ", \"vscp-class\" : 70");
  check((16 == v.size()) && (VSCP_CLASS1_MEASUREMENT32 == v[0].vscp_class) && (4 == v[0].data.size()),
        "CLASS1.MEASUREMENT32: 4 bytes");

  v = firstReading(sim + ", \"vscp-class\" : 60");
  check((16 == v.size()) && (VSCP_CLASS1_MEASUREMENT64 == v[0].vscp_class) && (8 == v[0].data.size()),
        "CLASS1.MEASUREMENT64: 8 bytes");

  v  = firstReading(sim + ", \"coding\" : \"string\"");
  pe = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6);
  check((NULL != pe) && (0x40 == (pe->data[0] & 0xE0)) &&
          near(atof(std::string(pe->data.begin() + 1, pe->data.end()).c_str()), 31, 0.001),
        "CLASS1.MEASUREMENT, string coding: \"31\"");

  v  = firstReading(sim + ", \"coding\" : \"normalized\"");
  pe = find(v, VSCP_TYPE_MEASUREMENT_ACCELERATION, 1);
  check((16 == v.size()) && (NULL != pe) && (0x81 == pe->data[0]) && (pe->data.size() >= 3) &&
          near(getNormalized(pe->data.data(), pe->data.size()), -0.25 * G, 0.002),
        "CLASS1.MEASUREMENT, normalized integer coding: acceleration y " +
          (pe ? std::to_string(getNormalized(pe->data.data(), pe->data.size())) : std::string("-")));
  pe = find(v, VSCP_TYPE_MEASUREMENT_MAGNETIC_FLUX_DENSITY, 2);
  check((NULL != pe) && (0x82 == pe->data[0]) &&
          (fabs(getNormalized(pe->data.data(), pe->data.size()) * 1e6 - m[2]) <= 0.04),
        "... flux density z (negative, small), tesla " +
          (pe ? std::to_string(getNormalized(pe->data.data(), pe->data.size())) : std::string("-")));
  pe = find(v, VSCP_TYPE_MEASUREMENT_PRESSURE, 7);
  check((NULL != pe) && (0x87 == pe->data[0]) && near(getNormalized(pe->data.data(), pe->data.size()), 101325, 1e-6),
        "... pressure 101325 Pa");

  // ---- Logging ----

  {
    // A log file that cannot be opened must not stop the driver
    std::string cfg = "{ \"interval\" : 1, \"autodetect\" : false, \"firmware-folder\" : \"" + g_folder +
                      "\", \"sensors\" : [ { \"device\" : \"simulate:0,0,1,0,0,0\" } ], "
                      "\"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : true, "
                      "\"file-path\" : \"/does-not-exist/vscpl2drv-test.log\" } }";
    long h = pOpen(cfg.c_str(), (const char *) g_guid);
    check(0 != h, "A log file that cannot be opened: VSCPOpen still works");
    if (h) {
      check(!reading(h).empty(), "A log file that cannot be opened: readings are sent");
      pClose(h);
    }
  }

  // ---- Interval ----

  {
    long h = pOpen(config(sim).c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with interval 1 s");
    if (h) {
      reading(h);
      auto t0 = std::chrono::steady_clock::now();
      int n   = 0;
      for (int i = 0; i < 3; i++) {
        if (16 == reading(h).size()) {
          n++;
        }
      }
      // reading() waits 0.3 s after the last event of each reading
      double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      printf("      3 readings in %.2f s\n", s);
      check((3 == n) && (s > 2.5) && (s < 3.6), "Readings 1 s apart");
      pClose(h);
    }
  }

  // ---- Errors ----

  event_t e;
  {
    // A configured sensor is used even if it does not answer (it may get
    // power later): it is reported with CLASS1.ERROR
    long h =
      pOpen(config(sensor("none", "\"index\" : 6, \"zone\" : 1, \"subzone\" : 2")).c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with a configured sensor that does not answer");
    if (h) {
      bool ok = receive(h, e);
      check(ok && (VSCP_CLASS1_ERROR == e.vscp_class) && (VSCP_TYPE_ERROR_HARDWARE == e.vscp_type) &&
              (3 == e.data.size()) && (6 == e.data[0]) && (1 == e.data[1]) && (2 == e.data[2]),
            "Sensor not answering: CLASS1.ERROR hardware error, index 6, zone 1, subzone 2");
      check(!receive(h, e, 2500), "... reported once");
      pClose(h);
    }
  }

  check(errorReading(sensor("0,0,1,0,0,0", "\"address\" : \"" OTHER_ADDRESS "\", \"index\" : 3"), 3),
        "Address \"" OTHER_ADDRESS "\": the sensor is looked for there (nothing answers: CLASS1.ERROR)");

  check(0 == pOpen(std::string("{ \"autodetect\" : true, \"autodetect-devices\" : [ \"simulate:none\" ], "
                               "\"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }")
                     .c_str(),
                   (const char *) g_guid),
        "Nothing configured and nothing found: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"/dev/does-not-exist\" } ]").c_str(), (const char *) g_guid),
        "Missing I2C bus: VSCPOpen fails");

  check(0 == pOpen(config("\"sensors\" : [ { \"device\" : \"/dev/spidev99.0\" } ]").c_str(), (const char *) g_guid),
        "Missing SPI device: VSCPOpen fails");

  check(0 == pOpen(config(sensor("0.5,1,0,0,0")).c_str(), (const char *) g_guid),
        "Bad simulated sensor (five values): VSCPOpen fails");

  check(0 == pOpen(config(sensor("0,0,1,2500,0,0")).c_str(), (const char *) g_guid),
        "Simulated sensor beyond 2000 °/s: VSCPOpen fails");

  check(0 == pOpen(config(sensor("0,0,1,0,0,0,heading=360")).c_str(), (const char *) g_guid),
        "Simulated sensor with heading 360°: VSCPOpen fails");

  check(0 == pOpen(config(sensor("0,0,1,0,0,0,altitude=100")).c_str(), (const char *) g_guid),
        "Simulated sensor with an unknown value: VSCPOpen fails");

  // ---- Autodetection ----

  {
    std::string cfg = sensor("0,0,1,0,0,0,temperature=20") +
                      ", \"autodetect\" : true, \"vscp-class\" : 1060, \"firmware-folder\" : \"" + g_folder +
                      "\", \"autodetect-devices\" : [ \"simulate:none\", "
                      "\"simulate:0,0,1,0,0,60,temperature=30\", \"simulate:0,-1,0,-30,0,0,temperature=22,bhi360\" ]";
    // config() turns autodetection off, so the configuration is built here
    std::string full = std::string("{ \"interval\" : 1, ") + cfg +
                       ", \"logging\" : { \"console-enable-log\" : false, \"file-enable-log\" : false } }";
    long h = pOpen(full.c_str(), (const char *) g_guid);
    check(0 != h, "VSCPOpen with autodetection");
    if (h) {
      v                  = reading(h);
      const event_t *t6  = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 6);
      const event_t *t14 = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 14);
      const event_t *t22 = find(v, VSCP_TYPE_MEASUREMENT_TEMPERATURE, 22);
      const event_t *r20 = find(v, VSCP_TYPE_MEASUREMENT_ANGLE, 20);
      const event_t *z10 = find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 10);
      const event_t *x16 = find(v, VSCP_TYPE_MEASUREMENT_FREQUENCY, 16);
      check((27 == v.size()) && (NULL != t6) && (fabs(getDouble(&t6->data[4]) - 20) <= 0.006) && (NULL != t14) &&
              (fabs(getDouble(&t14->data[4]) - 30) <= 0.006) && (NULL != t22) &&
              (fabs(getDouble(&t22->data[4]) - 22) <= 0.006) && (NULL != r20) &&
              near(getDouble(&r20->data[4]), -90, 0.0001) && (NULL != z10) &&
              near(getDouble(&z10->data[4]), 10, 0.002) && (NULL != x16) && near(getDouble(&x16->data[4]), -5, 0.002),
            "Configured sensor keeps index 0; the two found (a BHI260AP and a BHI360) get indexes 8 and 16");
      pClose(h);
    }
  }

  unlink(link260.c_str());
  unlink(link360.c_str());
  rmdir(g_folder.c_str());

  printf("\n%d passed, %d failed\n", g_passed, g_failed);
  return g_failed ? 1 : 0;
}
