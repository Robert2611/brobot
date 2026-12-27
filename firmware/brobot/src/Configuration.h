// print the values of the controller for every sample
//#define DEBUG

// access point for the web page, the password needs at least 8 characters
#define WIFI_SSID "BroBot"
#define WIFI_PASSWORD "brobot1234"
// the remote always sends on channel 1
#define WIFI_CHANNEL 1

#define PIN_LED 2
#define PIN_INTERRUPT 4
#define PIN_M1_STEP 16
#define PIN_M1_DIR 15
#define PIN_M2_STEP 33
#define PIN_M2_DIR 32
#define PIN_ENABLE 23
#define PIN_MICROSTEP_0 19
#define PIN_MICROSTEP_1 18
#define PIN_MICROSTEP_2 17

#define FULLSTEPS_PER_ROATION 200
#define WHEEL_DIAMETER_CM 7.0
// Distance between the centers of the wheels, defines how far programs turn:
// increase it if the robot turns too little. Can be changed on the web page.
// Measured 11cm, the robot turned a bit too little with it.
#define WHEEL_DISTANCE_CM 11.5
// measure the turns of programs with the sensor instead of counting the steps
//#define TURN_WITH_GYRO
// only for TURN_WITH_GYRO: change to -1 if programs stop with a wrong turning direction
#define YAW_DIRECTION 1

// Set the current orientation as angle zero: Enable this, hold the robot upright
// and still during the start and copy the first three printed values to
// ACCEL_OFFSETS. The motors stay off in this mode.
//#define CALIBRATE_ACCEL

// x, y, z offset of the accelerometer, factory calibration is used if not defined
//#define ACCEL_OFFSETS {0, 0, 0}
